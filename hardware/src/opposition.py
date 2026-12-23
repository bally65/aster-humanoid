# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Numerical force-closure screening. One tendon for each finger, coupled joints;
shared passive returns fit across all load directions at a single nominated diameter."""

import numpy as np
import scipy.sparse as sp
from digits import YL
from geometry import Y, at, mat, ry, unit, v
from grip import CEN, RTEST, finger_poses, grippose, lever, sk, strip
from scipy.optimize import brentq, linprog

TESTY = 0.0
REF = v(-16.12, TESTY, -101)


def thumb(mesh, C, P, t=-46.0):
    f = finger_poses(0)
    t1 = f[0] @ mat(a=ry(t))
    j1 = t1 @ np.linalg.inv(f[0]) @ f[1]

    def probe(q):
        a = j1 @ mat(a=ry(q))
        p = at(a @ np.linalg.inv(f[1]), mesh["D01_P"])
        cc = strip(p, CEN)
        return np.linalg.norm(cc - CEN) - RTEST, cc, a

    q = brentq(
        lambda b: probe(b)[0], 0, next(b for b in range(2, 70, 2) if probe(b)[0] < 0)
    )
    _, cc, a = probe(q)
    cp = v(cc[0], YL[0], cc[1])
    n = unit(v(CEN[0] - cc[0], 0, CEN[1] - cc[1]))
    C[0] = [t, q]
    return [
        dict(
            k=f"D0{j}",
            i=0,
            j=j,
            q=u,
            axis=k[:3, 1],
            ctr=k[:3, 3],
            cp=cp,
            n=n,
            pad_z=at(np.linalg.inv(a), cp)[2],
            cos=n @ (-a[:3, 0]),
        )
        for j, (k, u) in enumerate([(f[0], t), (j1, q)])
    ]


def situation(mesh, t=-46.0, palm=True):
    C, P = grippose(mesh)
    Q = thumb(mesh, C, P, t)
    J = Q + [p for p in P if p["i"] > 0]
    P = [Q[1]] + P if palm else [Q[1]] + P[:-2]
    return C, P, J


def Gmat(P, J, mu=0.50, cent=REF, fac=8, loss=(1.0, 0.8, 0.64)):
    a = len(P) * fac
    b = len(J)
    W = np.zeros((6, a))
    M = np.zeros((b, a))
    D = np.zeros((len(P), a))
    B = np.zeros((b, 5))
    fr = np.zeros((len(P), a))
    for k, p in enumerate(P):
        n = p["n"]
        s = unit(np.cross(n, Y))
        u = np.cross(s, n)
        co = n[:, None] + mu * (
            s[:, None] * np.cos(np.arange(fac) * 2 * np.pi / fac)
            + u[:, None] * np.sin(np.arange(fac) * 2 * np.pi / fac)
        )
        w = slice(k * fac, (k + 1) * fac)
        W[:3, w] = co
        W[3:, w] = sk(p["cp"] - cent) @ co
        D[k, w] = 1.0
        for z, v in enumerate(J):
            if p["i"] == v["i"] and p["j"] >= v["j"]:
                M[z, w] = v["axis"] @ sk(p["cp"] - v["ctr"]) @ co
    for z, v in enumerate(J):
        a = v["i"]
        j = v["j"]
        alpha = v["q"]
        eta = loss[j]
        # The thumb base wraps its palmar drive cord over its circular cheek during extension.
        r = 4.3 if a == 0 and j == 0 else lever(alpha, j)
        B[z, a] = r * eta
    return W, M, D, B


def drive(I=0.165, eta=0.67, factor=1.0):
    # The supplier does not provide usable thermal constants. Use 62 mN m only as an unverified numerical ceiling.
    # This parameter is dimensioned as a tuneable controller request, not a measured current law.
    return (
        min(0.062, 0.062 * max(0.0, (I - 0.060) / (0.165 - 0.060)))
        * 1000
        / 2.95
        * eta
        * factor
    )


def fit(
    P,
    J,
    directions,
    mu=0.50,
    I=0.165,
    eta=0.67,
    gain=1.0,
    loss=(1.0, 0.80, 0.64),
    peak=16.0,
    base=1.5,
    desired=None,
    cent=REF,
    fac=8,
    equivalent=False,
    margin=0.0,
    minpower=0.0,
    force_floor=0.0,
    limits=(240.0,) * 4,
    pmax=12.0,
    target=None,
):
    # Linear program with one return vector for all independent gravity trials; compare to perfectly limp return.
    W, M, D, B = Gmat(P, J, mu, cent, fac, loss)
    b, a = M.shape
    d = len(directions)
    assert b == 14
    B = np.c_[B, np.eye(b)[:, [2, 5, 8, 11]]]
    t = a + 9
    Wk = np.vstack([np.column_stack((W, np.zeros((6, 9)))), np.column_stack((M, -B))])
    A = sp.block_diag([sp.csr_matrix(Wk)] * d, format="csr")
    # x = each trial [cone force rays, 5 spool tensions], common return moments and maximized gravity load
    J0 = np.vstack((np.zeros((6, b)), np.eye(b)))
    k = np.hstack([np.r_[-np.asarray(u), np.zeros(6 + b - len(u))] for u in directions])
    A = sp.hstack(
        [A, sp.csr_matrix(np.tile(J0, (d, 1))), sp.csr_matrix(k[:, None])], format="csr"
    )
    load = np.zeros(A.shape[0])
    cost = np.zeros(A.shape[1])
    cost[-1] = -1
    Dk = np.c_[D, np.zeros((len(D), 9))]
    ub = [pmax if p["i"] >= 0 else 15.0 for p in P]
    A0 = sp.block_diag([sp.csr_matrix(Dk)] * d, format="csr")
    K = sp.hstack([A0, sp.csr_matrix((d * len(D), b + 1))])
    cap = drive(I, eta, gain)
    lim = ([(0, None)] * a + [(minpower, cap)] * 5 + [(0, c) for c in limits]) * d
    if desired is not None:
        lim.extend([(u, u) for u in desired])
    else:
        lim.extend([(base, peak) for j in J])
    lim.append((0.0, None) if target is None else (target * 9.80665,) * 2)
    if force_floor > 0.0:
        K = sp.vstack((K, -K))
        ub = ub * d + [-force_floor] * len(ub) * d
    else:
        ub = ub * d
    sol = linprog(cost, K, ub, A, load, bounds=lim, method="highs")
    if not sol.success:
        return None
    x = sol.x[: -b - 1].reshape(d, t)
    return dict(
        kg=float(sol.x[-1] / 9.80665),
        springs=sol.x[-b - 1 : -1],
        T=x[:, a : a + 5],
        stops=x[:, a + 5 :],
        cap=cap,
        N=x[:, :a] @ D.T,
        torques=x[:, :a] @ M.T,
        forces=((x[:, :a, None] * W[:3].T).reshape(d, len(P), fac, 3)).sum(2),
        residual=max(abs(A @ sol.x - load)),
    )
