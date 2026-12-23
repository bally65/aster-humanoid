# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Cylinder contact search on the modelled finger pads. Object and hand share local G frame (mm)."""

import numpy as np
from digits import LENS, initial, neutral
from geometry import DEG, WG, G, W, at, mat, ry, unit, v
from scipy.optimize import brentq
from shapely import MultiPoint
from shapely.geometry import Point
from shapely.ops import nearest_points


def finger_poses(i):
    return [np.linalg.inv(WG) @ initial(i, j) for j in range(len(LENS[i]))]


def strip(p, c):
    # convex contact-pad projection along the test cylinder. Returns nearest point in XZ.
    f = MultiPoint(p[:, [0, 2]]).convex_hull
    q = nearest_points(f, Point(c))[0]
    return np.asarray(q.coords)[0]


def to_local(mesh):
    return {k: (p - W) @ G for k, (p, t) in mesh.items()}


def contacts(mesh, center, r, i, limits=[70, 78, 68], smooth=False):
    c = np.array(center)
    P = []
    ang = []
    qmat = mat()
    tf = finger_poses(i)
    for j, T in enumerate(tf):
        f = qmat @ T
        k = f"D{i}{j}"
        pad = mesh[k + "_P"]
        local = at(np.linalg.inv(T), pad)

        def prepare(t):
            a = f @ mat(a=ry(t))
            g = at(a, local)
            cc = strip(g, c)
            return a, cc, g

        def gap(t):
            return np.linalg.norm(prepare(t)[1] - c) - r

        mg = limits[j]
        if gap(0) < -0.001:
            return None
        try:
            stop = next(
                (a for a in list(np.arange(5.0, mg, 5.0)) + [mg] if gap(a) <= 0), None
            )
            if stop is None:
                ang.extend([mg] + [0.0] * (len(tf) - j - 1))
                break
            w = 0.0 if abs(gap(0)) < 0.0008 else brentq(gap, 0, stop, xtol=1e-7)
        except ValueError:
            return None
        a, cc, g = prepare(w)
        jj = np.argmin(np.linalg.norm(g[:, [0, 2]] - cc, axis=1))
        # Closest feature, use a point on its edge. y error is bounded by the pad half width.
        y = g[jj, 1]
        if abs(w) < 0.001 and j == 0:
            # Extended proximal pad touches along a line in Y. Nominal resultant on pad centreline.
            y = f[1, 3] + (cc[1] - f[2, 3]) * f[1, 2] / f[2, 2]
        cp = v(cc[0], y, cc[1])
        normal = unit(v(c[0] - cc[0], 0, c[1] - cc[1]))
        qmat = a @ np.linalg.inv(T)
        ang.append(w)
        # check pad-normal error and whether nearest point is near an edge
        fp = at(np.linalg.inv(a), cp)
        P.append(
            dict(
                k=k,
                i=i,
                j=j,
                q=w,
                cp=cp,
                n=normal,
                axis=f[:3, 1],
                ctr=f[:3, 3],
                pad_x=fp[0],
                pad_z=fp[2],
                cos=float(normal @ (-a[:3, 0])),
            )
        )
    return ang, P


def trace(mesh, center, r, n=4):
    C = neutral()
    P = []
    for i in range(1, n + 1):
        o = contacts(mesh, center, r, i)
        if o is None:
            return None
        C[i], a = o
        P.extend(a)
    return C, P


CEN = np.array([-16.12, -101.0])
RTEST = 10.0
MID = v(CEN[0], 2.5, CEN[1])
RAD = 2.95


def palm(a):
    # normals oriented toward the centre. Finite contact only on the PU pad
    n = v(-0.55, 0, -np.sqrt(1 - 0.55**2))
    return [
        dict(k="thenar", i=-1, j=-1, cp=v(CEN[0], y, CEN[1]) - RTEST * n, n=n)
        for y in (-6.0, 6.0)
    ]


def grippose(mesh):
    C, P = trace(mesh, CEN, RTEST)
    C[0] = [-46.0, 18.0]
    return C, P + palm(0)


def lever(q, j):
    a = 0.5 * q * DEG
    # tangential guide outlets, knuckle radius lower bound
    return 4.5 * np.cos(a) + (5.1 if j else 6.0) * np.sin(a)


def sk(u):
    x, y, z = u
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
