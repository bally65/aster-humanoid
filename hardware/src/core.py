# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Parametric machining primitives. All transforms are right handed. Nominal thread diameter in joint model.
Every solid carries a stable part key, body frame, process and mass basis. Units mm, g."""

from functools import lru_cache

import build123d as b
import numpy as np
from geometry import DEG, X, Y, Z, at, mat, unit, v
from shapely.geometry import Point
from shapely.ops import unary_union

STEEL = "617682"
AL = "B5C6CA"
CLR = "DEE2DD"
BRONZE = "C88954"
PT = "168D97"
DARK = "1A303C"
COPPER = "D98243"
INS = "203C50"
SNOW = "F0EDE4"
ORANGE = "FA8747"
TEAL = "0B686B"
GUN = "354D60"
density = {
    "6061": 0.00270,
    "7075": 0.00281,
    "SS": 0.00793,
    "SCM": 0.00785,
    "POM": 0.00141,
    "PA12": 0.00102,
    "GF": 0.00185,
    "Cu": 0.0086,
    "PU": 0.00116,
    "PE": 0.00098,
    "TPU": 0.00116,
    "PETG": 0.00127,
}


def vec(x):
    return tuple(map(float, x))


def pos(x):
    return b.Pos(*vec(x))


def axes(M):
    return b.Plane(
        origin=vec(M[:3, 3]), x_dir=vec(M[:3, 0]), z_dir=vec(M[:3, 2])
    ).location


def orient(d):
    u = unit(d)
    hx = unit(np.cross(Y if abs(u[1]) < 0.89 else Z, u))
    return np.column_stack((hx, np.cross(u, hx), u))


def loc(p, d=Z):
    return axes(mat(p, orient(d)))


def circ(r, n, a=0):
    return [
        (float(r * np.cos(t * DEG)), float(r * np.sin(t * DEG)))
        for t in np.arange(n) * 360 / n + a
    ]


def box(p, size, r=0, ax=Z):
    o = b.Box(*vec(size))
    if r:
        o = b.fillet(o.edges().filter_by(b.Axis((0, 0, 0), vec(ax))), float(r))
    return pos(p) * o


def cub(x1, x2, y1, y2, z1, z2, r=0, ax=Z):
    return box(v(x1 + x2, y1 + y2, z1 + z2) / 2, v(x2 - x1, y2 - y1, z2 - z1), r, ax)


def cyl(p, d, h, r, ri=0):
    q = b.Cylinder(float(r), float(h))
    if ri:
        q = q - b.Cylinder(float(ri), float(h + 2))
    return loc(p, d) * q


def cut(o, p, d, r, h=1200):
    return o - cyl(p, d, h, r)


def holes(o, P, d, r, h=1200):
    if not len(P):
        return o
    return o.cut(*[cyl(p, d, h, r) for p in P])


def gro(o, p, a, pts, r):
    return holes(
        o, [np.asarray(p) + q[0] * a[:, 0] + q[1] * a[:, 1] for q in pts], a[:, 2], r
    )


def branch(a, bp, ra, rb=None):
    return (
        Point(a)
        .buffer(ra, quad_segs=18)
        .union(Point(bp).buffer(ra if rb is None else rb, quad_segs=18))
        .convex_hull
    )


def organic(lines, r=2):
    g = unary_union([branch(*x) for x in lines])
    return (
        g.buffer(r, quad_segs=16)
        .buffer(-r, quad_segs=16)
        .simplify(0.07, preserve_topology=True)
    )


def poly2(o):
    if not o.is_valid:
        o = o.buffer(0)
    assert o.geom_type == "Polygon", o.geom_type

    def make(c):
        return b.Polygon(*[vec(p) for p in list(c.coords)[:-1]], align=None)

    res = make(o.exterior)
    for c in o.interiors:
        res = res - make(c)
    return res


def planar(pl, h, holes2):
    for x, y, rad in holes2:
        pl = pl - b.Pos(float(x), float(y)) * b.Circle(float(rad))
    return b.extrude(pl, amount=h, dir=(0, 0, 1))


def yz(x):
    return mat(x * X, np.column_stack((Y, Z, X)))


def xz(y):
    return mat(y * Y, np.column_stack((X, Z, -Y)))


def slab(p, m, h, hh=()):
    return axes(m) * planar(poly2(p), h, hh)


def tidy(o):
    s = o.solids()
    if len(s) != 1 or not o.is_valid:
        raise ValueError(("bad solid", len(s), o.is_valid))
    sh = s[0]
    if sh.volume < 1e-5:
        raise ValueError(sh.volume)
    return sh


def datafunc(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (float, np.floating)):
        return float(x)
    if isinstance(x, np.integer):
        return int(x)
    raise TypeError(str(x))


@lru_cache(None)
def screwform(d, length, ty):
    head, hei, key = {
        1.6: (3, 1.6, 1.5),
        2: (3.8, 2, 1.5),
        2.5: (4.5, 2.5, 2),
        3: (5.5, 3, 2.5),
        4: (7, 4, 3),
        5: (8.5, 5, 4),
        6: (10, 6, 5),
    }[d]
    if ty == "LOW":
        head, hei, key = {
            1.6: (3.1, 0.95, 0.9),
            2: (3.8, 1.2, 1.27),
            3: (5.5, 2, 2),
            4: (7, 2.8, 2.5),
        }[d]
    if ty == "CS":
        # Full screw length is measured from the flush face
        hi = (head + 0.5 - d) / 2
        o = cyl([0, 0, -(hi + length) / 2], Z, length - hi, d / 2) + b.Pos(
            0, 0, -hi / 2
        ) * b.Cone(d / 2, head / 2 + 0.25, hi)
        o -= b.Pos(0, 0, -hi * 0.67) * b.extrude(
            b.RegularPolygon(0.73 * key / np.sqrt(3), 6), amount=hi
        )
        return tidy(o)
    # shank shown with cosmetic major diameter, socket and head share true location
    o = cyl((0, 0, -length / 2), Z, length, d / 2) + cyl(
        (0, 0, hei / 2), Z, hei, head / 2
    )
    o -= b.Pos(0, 0, 0.44 * hei) * b.extrude(
        b.RegularPolygon(key / np.sqrt(3), 6), amount=hei
    )
    return tidy(o)


class Model:
    def __init__(self):
        self.parts = {}
        self.catalog = {}
        self.plates = {}
        self.screws = []
        self.routes = []
        self.anchors = []
        self.groups = {}

    def add(
        self,
        ref,
        owner,
        M,
        o,
        name,
        matl="6061",
        color=AL,
        weight=None,
        code=None,
        process=None,
        notes="",
        role="part",
        section=None,
        split=False,
    ):
        assert ref not in self.parts, ref
        try:
            o = tidy(o)
        except Exception as er:
            raise RuntimeError(ref) from er
        vol = o.volume
        if weight is None:
            weight = vol * density[matl]
        if code is None:
            code = ref
        if process is None:
            process = "CNC" if matl not in ["BUY", "KIT"] else "外購"
        cen = at(M, vec(o.center()))
        meta = dict(
            id=ref,
            owner=owner,
            code=code,
            name=name,
            process=process,
            material=matl,
            vol=vol,
            gram=weight,
            com=cen,
            transform=M,
            role=role,
            color=color,
            notes=notes,
        )
        w = axes(M) * o
        w.label = ref
        w.color = b.Color(*[int(color[i : i + 2], 16) / 255 for i in (0, 2, 4)])
        self.parts[ref] = (meta, w)
        self.groups.setdefault(owner, []).append(ref)
        if process not in ["外購", "組內", "線路", "標準件", "示意"]:
            if code not in self.catalog:
                self.catalog[code] = (meta, o)
            elif abs(self.catalog[code][0]["vol"] - vol) > 0.02:
                raise ValueError(
                    ("non-identical", code, vol, self.catalog[code][0]["vol"])
                )
        if section is not None:
            self.plates[code] = section
        return w

    def bolt(
        self, ref, owner, M, p, axis, d, length, grip, into, limit, ty="SH", notes=""
    ):
        # axis points outward, toward head from tapped side
        if length - grip > limit + 1e-5 or length - grip <= 0:
            raise ValueError((ref, length - grip, limit))
        if d == 4 and length == 24 and ty == "SH":
            # standard stock M4x25 plus measured precision shim
            self.add(
                ref + "_SHIM",
                owner,
                M,
                cyl(np.array(p) + 0.5 * axis, axis, 1.0, 4.3, 2.15),
                "精密平墊 4.3×8.6×1",
                "SS",
                STEEL,
                code="W43_1",
                process="標準件",
                role="fastener",
            )
            length = 25
            grip += 1.0
            p = np.array(p) + axis
            notes += " 1.0 mm 定厚墊套，實測後再配"
        mm = M @ mat(p, orient(axis))
        code = f"{ty}_M{d:g}x{length:g}"
        self.screws.append(
            dict(
                id=ref,
                type=code,
                owner=owner,
                seat=at(M, p),
                head_dir=M[:3, :3] @ axis,
                grip=grip,
                engage=length - grip,
                limit=limit,
                margin=limit - (length - grip),
                into=into,
                notes=notes,
            )
        )
        self.add(
            ref,
            owner,
            mm,
            screwform(d, length, ty),
            code,
            "SCM",
            GUN,
            code=code,
            process="標準件",
            role="fastener",
            notes=notes,
        )

    def pin(self, ref, owner, M, p, d, od, L, bore, tap, depth, cap, head=0, code=None):
        """Headless ground axle; tapped blind ends and two socket retainer screws."""
        q = cyl([0, 0, 0], Z, L, od / 2)
        for sign in [-1, 1]:
            q = cut(q, Z * sign * (L - depth) / 2, Z, tap / 2, depth + 0.002)
        T = M @ mat(p, orient(d))
        self.add(
            ref,
            owner,
            T,
            q,
            "端攻牙研磨軸",
            "SCM",
            STEEL,
            code=code,
            process="車削",
            notes=f"外徑 {od:g}，雙端 M{tap:g} 深 {depth:g}，模型牙徑採公稱",
        )
        for sign in [-1, 1]:
            tag = "A" if sign < 0 else "B"
            disc, th, slen = cap
            self.add(
                ref + "_R" + tag,
                owner,
                T,
                cyl(Z * sign * (L + th) / 2, Z, th, disc / 2, tap / 2 + 0.1),
                "軸端擋片",
                "SS",
                BRONZE,
                code=f"R{disc:g}x{th:g}d{tap:g}",
                process="車削",
                role="fastener",
            )
            self.bolt(
                ref + "_S" + tag,
                owner,
                T,
                Z * sign * (L / 2 + th),
                Z * sign,
                tap,
                slen,
                th,
                ref,
                depth,
                "LOW" if head else "SH",
            )

    def itemlist(self):
        return [z[0] for z in self.parts.values()]
