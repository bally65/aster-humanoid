# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Six right-hand sides per solid. No contact, joint compliance or prestress.
All six components are combined at the same instant. Unit system N mm MPa.
The equivalent translation and rotation come from a rigid least squares fit
at the loaded bore nodes. Wrist leverage is a small-angle sensitivity only.
"""

import hashlib
import json
import math
import sys
import time
from pathlib import Path

import cvxopt as cv
import gmsh
import numpy as np
from cvxopt import cholmod
from scipy import sparse as sp

X, Y, Z = np.eye(3)
I = np.eye(3)
DEG = math.pi / 180.0


def unit(x):
    return x / np.linalg.norm(x)


def v(*a):
    return np.array(a, dtype=float)


def mesh(key, h, path=None):

    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    cache = TMP / "fea" / f"{key}_{h}_{sha[:7]}.npz"
    cache.parent.mkdir(exist_ok=True, parents=True)
    if cache.exists():
        q = np.load(cache)
        return q["p"], q["t"], sha
    gmsh.initialize([])
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("General.NumThreads", 1)
    try:
        gmsh.model.add("article")
        model = gmsh.model
        model.occ.importShapes(str(path))
        model.occ.synchronize()
        assert len(model.getEntities(3)) == 1
        for name, value in [
            ("Mesh.MeshSizeExtendFromBoundary", 0),
            ("Mesh.MeshSizeFromPoints", 0),
            ("Mesh.MeshSizeFromCurvature", 12),
            ("Mesh.MeshSizeMax", h),
            ("Mesh.MeshSizeMin", min(0.6, h * 0.45)),
            ("Mesh.Algorithm", 6),
            ("Mesh.Algorithm3D", 1),
            ("Mesh.Optimize", 1),
            ("Mesh.ElementOrder", 1),
        ]:
            gmsh.option.setNumber(name, value)
        model.mesh.generate(3)
        ids, coords, _ = model.mesh.getNodes()
        T = model.mesh.getElementsByType(4)[1].reshape(-1, 4)
        u, inv = np.unique(T, return_inverse=True)
        p = coords.reshape(-1, 3)[np.argsort(ids)[np.searchsorted(np.sort(ids), u)]]
        t = inv.reshape(-1, 4).astype(np.int32)
        np.savez(cache, p=p, t=t)
    finally:
        gmsh.finalize()
    return p, t, sha


def band(P, pos, r, zrange=None, axis=2, tol=0.025):
    a, b = [i for i in range(3) if i != axis]
    ok = abs(np.hypot(P[:, a] - pos[0], P[:, b] - pos[1]) - r) <= tol
    if zrange is not None:
        ok &= (P[:, axis] >= zrange[0] - 0.001) & (P[:, axis] <= zrange[1] + 0.001)
    assert ok.sum() >= 5, (pos, r, axis, "nodes", ok.sum())
    return ok


def spinmat(d):
    x, y, z = d
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


import csv

BOUNDARY = "holes"


def bc(key, P):
    def ring(x, y, r, s=0.0):
        return [
            (x + r * np.cos(i * DEG), y + r * np.sin(i * DEG))
            for i in s + np.arange(8) * 45
        ]

    def holes(xy, r, depth=None, axis=2):
        return np.any([band(P, z, r, depth, axis, tol=0.00025) for z in xy], axis=0)

    def force(ok, f, center=(0, 0, 0), tor=(0, 0, 0)):
        # least-norm nodal distribution with exact resultant and moment about specified centre
        b = np.r_[f, tor].astype(float)
        cen = P[ok].mean(0)
        b[3:] = np.array(tor) - np.cross(cen - np.array(center), f)
        a = np.vstack(
            [np.tile(I, (1, ok.sum())), np.hstack([spinmat(p - cen) for p in P[ok]])]
        )
        out = np.zeros_like(P)
        w = np.linalg.lstsq(a, b, rcond=1.0e-11)[0]
        out[ok] = w.reshape(-1, 3)
        assert max(abs(a @ w - b)) < 1.0e-5
        return out

    if key == "S01":
        fixed = holes([(-30, -74), (-30, -102), (30, -74), (30, -102)], 3.3)
        load = holes(
            [
                (8 + 53 * np.cos(t), 53 * np.sin(t))
                for t in (81 + np.arange(10) * 36) * DEG
            ],
            2.25,
        )
        c = v(8.0, 0.0, 4.0)
    elif key == "C01L":
        fixed = holes(
            [
                (-34 + 15.18 * np.cos(a * DEG), 1191 - 15.18 * np.sin(a * DEG))
                for a in 30 + np.arange(6) * 60
            ],
            2.20,
        )
        load = holes([(-17, 1252), (-17, 1280), (43, 1252), (43, 1280)], 3.0)
        c = v(13.0, 1266.0, 12.0)
    elif key == "P01":
        fixed = holes([(y, 978.0) for y in (-23, 2, 30)], 2, axis=0) & (
            abs(P[:, 0]) > 106.4
        )
        load = holes(ring(0, 0, 41.5, 22.5), 2.0)
        c = v(0, 0, 983)
    elif key == "P_R7":
        fixed = holes([(y, -78.0) for y in (-28, -3, 25)], 2.2)
        load = holes(ring(0, 0, 49.0, 22.5), 2.2, (0.0, 5.0))
        c = v(0, 0, 3.5)
    elif key == "P_L7":
        fixed = holes([(y, 78.0) for y in (-28, -3, 25)], 2.2)
        load = holes(ring(0, 0, 49.0, 22.5), 2.2, (0.0, 5.0))
        c = v(0, 0, 3.5)
    elif key == "L02":
        fixed = holes([(-9, 5), (9, 5)], 2, (-74, -61.9), axis=1)
        load = holes(ring(0, 0, 49.0, 22.5), 2.2, (0.0, 10.0))
        c = v(0, 0, 5)
    else:
        raise ValueError(key)
    if BOUNDARY == "seated":
        # Optimistic comparison: treat the supported contact area as bonded.
        x, y, z = P.T
        if key in ("P_L7", "P_R7"):
            yc = y if key == "P_L7" else -y
            fixed |= (
                (abs(z) < 0.0002) & (yc >= 73.0) & (yc <= 83.0) & (x >= -35) & (x <= 31)
            )
        elif key == "L02":
            fixed |= (abs(y + 74.0) < 0.0002) & (x * x + (14.0 - z) ** 2 < 28.75**2)
        elif key == "S01":
            fixed |= (abs(z) < 0.0002) & np.any(
                [
                    (x - xx) ** 2 + (y - yy) ** 2 < 7.8**2
                    for xx in [-30, 30]
                    for yy in [-74, -102]
                ],
                axis=0,
            )
        else:
            raise ValueError("Full seating hypothesis undefined for " + key)
    assert (fixed & load).sum() == 0
    F = np.stack([force(load, q[:3], c, q[3:]) for q in np.eye(6)], axis=-1)
    return fixed, F, load, c


def signals(M, L):
    # Max norm from all 2,000 vectors, without decoupling the six components.
    i, j = np.triu_indices(6)
    yy = (M.transpose(0, 2, 1) @ M)[:, i, j]
    ll = (L[:, i] * L[:, j] * (1 + (i != j))).T.copy(order="C")
    o = np.zeros(len(yy))
    peak = np.zeros(len(L))
    where = np.zeros(len(yy), dtype=int)
    width = min(1600, max(64, 4800000 // len(L)))
    for n in range(0, len(yy), width):
        V = yy[n : n + width] @ ll
        o[n : n + len(V)] = V.max(1)
        where[n : n + len(V)] = V.argmax(1)
        np.maximum(peak, V.max(0), out=peak)
    return (
        np.sqrt(np.maximum(0, o)),
        np.sqrt(np.maximum(0, peak)),
        int(where[o.argmax()]),
    )


def solve(name, h, records, cache=True):
    key = name.split("_Rev")[0]
    source = name.replace("S01R", "S01")
    path = TARGET / (source + ".step")
    P, T, sha = mesh(name, h, path)
    t0 = time.time()
    rest, force, bores, centre = bc(key.replace("S01R", "S01"), P)
    nc = 6
    E = 69000.0
    nu = 0.33
    mu = E / (2 * (1 + nu))
    lam = E * nu / ((1 + nu) * (1 - 2 * nu))
    D = np.diag([2 * mu] * 3 + [mu] * 3)
    D[:3, :3] += lam
    coords = P[T]
    dx = coords[:, 1:] - coords[:, 0:1]
    vol = np.abs(np.linalg.det(dx)) / 6
    assert vol.min() > 1.0e-12
    G = np.linalg.inv(dx).transpose(0, 2, 1)
    G = np.concatenate([-G.sum(axis=1, keepdims=True), G], axis=1)
    B = np.zeros((len(T), 6, 12))
    for k in range(3):
        B[:, k, k::3] = G[:, :, k]
    for k, (i, j) in enumerate([(0, 1), (1, 2), (2, 0)]):
        B[:, k + 3, i::3] = G[:, :, j]
        B[:, k + 3, j::3] = G[:, :, i]
    d = (3 * T[:, :, None] + np.arange(3)).reshape(-1, 12)
    K = sp.csc_matrix((len(P) * 3,) * 2)
    for start in range(0, len(T), 14000):
        sl = slice(start, start + 14000)
        b = B[sl]
        ds = d[sl]
        ks = (b.transpose(0, 2, 1) @ D @ b) * vol[sl, None, None]
        K += sp.coo_matrix(
            (
                ks.ravel(),
                (np.repeat(ds, 12, axis=1).ravel(), np.tile(ds, (1, 12)).ravel()),
            ),
            shape=K.shape,
        ).tocsc()
    free = np.flatnonzero(~np.repeat(rest, 3))
    k = K[free][:, free]
    k = sp.tril(k).tocsc()
    x = np.zeros((K.shape[0], nc))
    A = cv.spmatrix(
        cv.matrix(k.data),
        cv.matrix(k.indices),
        cv.matrix(np.repeat(np.arange(len(free), dtype="i"), np.diff(k.indptr))),
        k.shape,
    )
    sol = cv.matrix(force.reshape(-1, nc)[free])
    cholmod.linsolve(A, sol)
    x[free] = np.array(sol)

    r = K @ x - force.reshape(-1, nc)
    assert abs(r[free]).max() < 1.0e-5
    stress = D @ B @ x[d]
    a, b, c, t, u, w = stress.transpose(1, 0, 2)
    vm = np.stack(
        [
            (a - b) * np.sqrt(0.5),
            (b - c) * np.sqrt(0.5),
            (c - a) * np.sqrt(0.5),
            t * np.sqrt(3),
            u * np.sqrt(3),
            w * np.sqrt(3),
        ],
        axis=1,
    )
    X = x.reshape(-1, 3, nc)
    fit = np.vstack([np.column_stack([I, -spinmat(p - centre)]) for p in P[bores]])
    coeff = np.linalg.lstsq(fit, X[bores].reshape(-1, 6), rcond=None)[0]
    errors = np.max(abs(force.reshape(-1, 6).T @ x - (force.reshape(-1, 6).T @ x).T))
    assert errors < 1.0e-7
    for case in records:
        file = Path(__file__).with_name("flat.npz")
        data = np.load(file, allow_pickle=False)
        L = data[key]
        ts = data["t"]
        rigid = L @ coeff.T
        projected = np.linalg.norm(
            rigid[:, :3] + np.cross(rigid[:, 3:], data[key + "_lever"]), axis=1
        )
        fitres = np.linalg.norm(
            ((X[bores].reshape(-1, 6) - fit @ coeff) @ L.T).reshape(-1, 3, len(L)),
            axis=1,
        ).max()
        svm, vm_time, iv = signals(vm, L)
        disp, disp_time, idis = signals(X, L)
        cmax = np.linalg.norm(rigid[:, :3], axis=1)
        tilt = np.linalg.norm(rigid[:, 3:], axis=1) * 1000
        code = (
            name
            + "_"
            + str(h)
            + "_"
            + case
            + ("_seated" if BOUNDARY == "seated" else "")
        )
        result = dict(
            code=name,
            original=key,
            case=case,
            E_MPa=E,
            poisson=nu,
            h=h,
            source_sha256=sha,
            load_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
            samples=len(L),
            nodes=len(P),
            elements=len(T),
            volume_mm3=vol.sum(),
            bore_nodes=int(sum(bores)),
            fixed_nodes=int(sum(rest)),
            displacement_max_mm=disp.max(),
            displacement_peak_s=ts[idis],
            vm_max_MPa=svm.max(),
            vm_peak_s=ts[iv],
            p99_MPa=np.percentile(svm, 99),
            residual_N=abs(r[free]).max(),
            energy_symmetry_error=errors,
            critical_xyz=coords[svm.argmax()].mean(0),
            center_peak_mm=cmax.max(),
            tilt_peak_mrad=tilt.max(),
            fit_residual_peak_mm=fitres,
            wrist_equivalent_mm=projected.max()
            if key not in ("P_L7", "P_R7")
            else None,
            wrist_equivalent_rms_mm=np.mean(projected**2) ** 0.5
            if key not in ("P_L7", "P_R7")
            else None,
            wrist_equivalent_time_s=ts[projected.argmax()]
            if key not in ("P_L7", "P_R7")
            else None,
            transform_sensitivity=coeff,
        )
        (TARGET / (code + ".json")).write_text(
            json.dumps(result, indent=1, default=lambda q: q.tolist())
        )
        if cache:
            np.savez_compressed(
                TMP / "fea" / (code + "_out.npz"),
                p=P,
                t=T,
                vm=svm,
                disp=disp,
                V=vol,
                vm_time=vm_time,
                disp_time=disp_time,
                rigid=rigid,
                projected=projected,
                basis=X,
            )
        if key in ("P_R7", "P_L7"):
            projected *= 0
        print(
            name,
            h,
            case,
            len(P),
            len(T),
            "mm %.5f MPa %.2f p99 %.2f tilt %.4f wrist %.4f fit %.6f sec %.1f"
            % (
                disp.max(),
                svm.max(),
                result["p99_MPa"],
                tilt.max(),
                projected.max(),
                fitres,
                time.time() - t0,
            ),
            flush=True,
        )


def compile_results():
    rows = [json.loads(f.read_text()) for f in sorted(TARGET.glob("*.json"))]
    with open(TARGET / "responses.csv", "w", encoding="utf-8-sig") as f:
        keys = [
            k for k in rows[0] if k not in ("transform_sensitivity", "critical_xyz")
        ]
        out = csv.DictWriter(f, keys, extrasaction="ignore")
        out.writeheader()
        out.writerows(rows)


def compare(out, sizes, seated):
    global TMP, TARGET, BOUNDARY
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    import build123d as b
    import core
    import hip_candidate
    import lower
    import ribs
    import trunk

    if not __debug__:
        raise RuntimeError("Keep FEA assertions enabled")
    TARGET = out
    TMP = out
    TARGET.mkdir(exist_ok=False, parents=True)
    BOUNDARY = "seated" if seated else "holes"
    m = core.Model()
    trunk.pelvis(m)
    lower.adaptpelvis(m)
    key = "P_R7"
    part = m.catalog[key][1]
    candidates = {
        key: part,
        key + "_Rev2": ribs.reinforce(key, part),
        key + "_Rev3": hip_candidate.hip(key, part, 3.0, 5.25, 56.0, -9.0),
    }
    for name, s in candidates.items():
        if not b.export_step(
            s, TARGET / (name + ".step"), timestamp="2000-01-01T00:00:00"
        ):
            raise ValueError(name)
        for h in sizes:
            solve(name, h, ["flat_twofast_cuda"], False)
    compile_results()


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=Path("build/hip"))
    p.add_argument("--sizes", type=float, nargs="+", default=[2.2, 1.7])
    p.add_argument("--seat", action="store_true")
    args = p.parse_args()
    if any(not 0.8 <= x <= 4 for x in args.sizes):
        p.error("Choose an element size between 0.8 and 4 mm.")
    compare(args.out, args.sizes, args.seat)
