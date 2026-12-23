# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Standalone P2 toe linkage. All coordinates are millimetres in the B03 neutral datum.
The motor, its flange, M13 hardware and M17 bearings are retained from the B03 fit study.
Only the drive position is reindexed. No dimensions below are a supplier production release.
"""

import math
from pathlib import Path

import build123d as b
import numpy as np
from shapely.geometry import Point
from shapely.geometry import box as sbox
from shapely.ops import unary_union

BASE = Path(__file__).resolve().parents[1]
from kin import B03_TOE, P2_TOE

RTOE, ROUT, TOFF, BCL = P2_TOE
RELIEF = 1.5
X, Y, Z = np.eye(3)
DEG = math.pi / 180


def pin_locations(t, R=RTOE, O=ROUT, off=TOFF, L=BCL):
    s = (off - t) * DEG
    A = np.array([-93.0 - R * math.sin(s), 24.5 + R * math.cos(s)])
    H = np.array([3.0, 39.0])
    d = H - A
    w = np.linalg.norm(d)
    if not abs(L - O) < w < L + O:
        raise ValueError("Four bar does not reach this toe angle")
    u = d / w
    h = (w * w + L * L - O * O) / (2 * w)
    B = A + h * u + math.sqrt(L * L - h * h) * np.array([-u[1], u[0]])
    phase = math.degrees(math.atan2(-(B - H)[0], (B - H)[1]))
    return A, B, phase


def pt(x):
    return tuple(map(float, x))


def yz(x):
    return b.Plane(origin=(x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)).location


def trans(d):
    return b.Pos(*pt(d))


def cylinder(x, y, z, h, r):
    return trans([x, y, z]) * b.Rot(0, 90, 0) * b.Cylinder(r, h)


def rect(x0, x1, y0, y1, z0, z1, r):
    a = b.Box(x1 - x0, y1 - y0, z1 - z0)
    if r:
        a = b.fillet(a.edges().filter_by(b.Axis.Z), r)
    return b.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * a


def plate(x, h, lines, holes=(), edges=None, r=3.0):
    def stem(p, q, ra, rb):
        return (
            Point(p)
            .buffer(ra, quad_segs=22)
            .union(Point(q).buffer(rb, quad_segs=22))
            .convex_hull
        )

    g = (
        unary_union([stem(*u) for u in lines])
        .buffer(r, quad_segs=18)
        .buffer(-r, quad_segs=18)
    )
    if edges is not None:
        g = g.intersection(sbox(*edges))
    g = g.simplify(0.045, preserve_topology=True)
    assert g.geom_type == "Polygon" and g.is_valid

    def path(ring):
        return b.Polygon(*[pt(a) for a in list(ring.coords)[:-1]], align=None)

    o = path(g.exterior)
    for v in g.interiors:
        o -= path(v)
    for y, z, R in holes:
        o -= b.Pos(y, z) * b.Circle(R)
    return yz(x) * b.extrude(o, amount=h, dir=(0, 0, 1))


def good(o, key, col):
    sols = o.solids()
    if len(sols) != 1 or not o.is_valid or sols[0].volume < 1.0:
        raise ValueError(key + " invalid")
    s = sols[0]
    s.label = key
    s.color = b.Color(*[v / 255 for v in bytes.fromhex(col)])
    return s


def crank():
    a, c, phi = pin_locations(0)
    s = cylinder(72.5, 3.0, 39.0, 9.0, 16.9)
    # The shoulder bolt is indexed at local 90 degrees. Omit the two adjacent output holes.
    # The retained four mounting screws stay on a radius 12 mm circle.
    for i in range(3):
        t = DEG * (phi + 30 + i * 120)
        s -= cylinder(77.0, 3 + 9.5 * math.cos(t), 39 + 9.5 * math.sin(t), 7.4, 2.20)
    for i in [0, 3, 4, 5]:
        t = DEG * (phi + i * 60)
        y, z = 3 + 12 * math.cos(t), 39 + 12 * math.sin(t)
        s -= cylinder(72.5, y, z, 12.0, 2.14)
        height = 3.75 - 2.14
        s -= (
            b.Pos(68 + (height - 0.30) / 2, y, z)
            * b.Rot(0, -90, 0)
            * b.Cone(2.14, 4.05, height + 0.30)
        )
    s -= cylinder(71.0, *c, 6.02, 2.0)
    s -= cylinder(72.5, 3.0, 39.0, 13.0, 3.68)
    return good(s, "M11P", "CC8942")


def coupler():
    a, c, _ = pin_locations(0)
    z = (c - a) / np.linalg.norm(c - a)
    l = a + 13 * z
    h = c - 13 * z
    s = plate(
        63.0,
        4.0,
        [(a, l, 5.5, 3.25), (l, h, 3.25, 3.25), (h, c, 3.25, 5.5)],
        [(*a, 2.54), (*c, 2.54)],
    )
    return good(s, "M12P", "BBCFD4")


def rocker():
    a, c, _ = pin_locations(0)
    s = rect(57.0, 133.0, -154.5, -114.0, 5.5, 12.0, 12.0)
    s += rect(59.0, 131.0, -127.0, -91.75, 5.50, 10.50, 5.4)
    for side in [-1, 1]:
        x = 95.0 + 23.0 * side
        g = [
            ((-119.0, 10.0), (-93.0, 24.50), 5.95, 8.0),
            ((-131.0, 10.0), (-101.0, 17.0), 4.0, 5.0),
        ]
        if side < 0:
            g.extend(
                [
                    ((-93.0, 24.5), tuple(a), 7.95, 5.6),
                    ((-121.0, 10.0), (-108.0, 34.0), 4.45, 3.1),
                    ((-108.0, 34.0), tuple(a), 3.1, 5.6),
                ]
            )
        s += plate(
            x - 3.0, 6.0, g, [(-93.0, 24.5, 5.01)], edges=(-135.0, 6.0, -84.0, 62.0)
        )
    s -= cylinder(72.0, *a, 6.2, 2.0)
    for j in range(3):
        s -= rect(77.0 + 13 * j, 87.0 + 13 * j, -149.0, -120.0, 4.0, 13.0, 4.8)
    return good(s, "M16P", "0A7775")


def pad():
    # One continuous PU coupon, flat adhesive face. Ramp inclines over 7 mm, no open seam.
    s = rect(55.5, 134.5, -157.0, -91.25, 0.0, 5.50, 10.0)
    relief = b.Polygon(
        (-162.0, -2.0),
        (-162.0, RELIEF),
        (-117.0, RELIEF),
        (-110.0, 0.0),
        (-110.0, -2.0),
        align=None,
    )
    s -= yz(50.0) * b.extrude(relief, amount=91.0, dir=(0, 0, 1))
    return good(s, "M20P", "263C4F")


def assembly(original):
    a, bend, phi = pin_locations(0)
    a0, b0, oldphi = pin_locations(0, *B03_TOE)
    dphi = phi - (oldphi + 30.0)
    loc = b.Pos(65, 3, 39) * b.Rot(dphi, 0, 0) * b.Pos(-65, -3, -39)
    out = []
    for obj in original:
        k = obj.label
        piece = obj
        if k in ("M11", "M12", "M16", "M20", "M11_B3"):
            continue
        if k == "TM1_O" or k.startswith("M11_B"):
            piece = loc * obj
        if k in ("M13H", "M14H"):
            piece = trans([0, *(bend - b0)]) * obj
        if k in ("M13F", "M14F"):
            piece = trans([0, *(a - a0)]) * obj
        piece.label = k
        out.append(piece)
    out += [crank(), coupler(), rocker(), pad()]
    assert len(out) == 47
    return b.Compound(children=out, label="ASTER_FootP2")
