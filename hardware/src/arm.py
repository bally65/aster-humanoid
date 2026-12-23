# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
import build123d as b
import numpy as np
from core import (
    AL,
    BRONZE,
    DARK,
    STEEL,
    TEAL,
    axes,
    box,
    cub,
    cut,
    cyl,
    holes,
    organic,
    poly2,
    slab,
    yz,
)
from drive import RS5back, qdd
from geartrain import carriage, reducer
from geometry import UF, WF, WU, X, Z, at, elbow, mat, z5
from lift_params import YMOT
from shapely.geometry import Point
from shapely.geometry import box as sbox
from shapely.ops import unary_union
from shoulder import sole


def bearing(H, ref, owner, M, p, sg, kind):
    D, d, bw, mi, mo, weight = {
        "688ZZ": (16, 8, 5, 9.8, 14.1, 4.0),
        "623ZZ": (10, 3, 4, 5.3, 8.2, 1.6),
    }[kind]
    for l, (od, bore, t, col, frac) in enumerate(
        [
            (D, mo, bw, STEEL, 0.44),
            (mi, d, bw, BRONZE, 0.3),
            (mo - 0.02, mi + 0.02, bw - 0.5, DARK, 0.26),
        ]
    ):
        own = owner if l != 1 else ("E" if owner == "U" else "W")
        H.add(
            ref + "_" + str(l),
            own,
            M,
            cyl(p, X, t, od / 2, bore / 2),
            kind + [" 外圈", " 內圈", " 滾道及防塵蓋"][l],
            "BUY",
            col,
            frac * weight,
            kind if l == 0 else kind + "_SUB",
            "外購" if l == 0 else "組內",
            "內外圈分割為示意，安裝以內外徑和總寬為準",
            "bearing",
        )


def spacer(H, ref, own, M, x, y, z, d, D, L, code, material="SS"):
    H.add(
        ref,
        own,
        M,
        cyl([x, y, z], X, L, D / 2, d / 2),
        "隔距套 " + code,
        material,
        STEEL,
        code=code,
        process="車削",
    )


def sideprofile(sg=-1):
    a, bp, L, r = elbow(0)
    A = (1.0, 147.0)
    B = (35.0, 147.0)
    C = (-2.5, 32.25)
    D = (12.9, 111.0)
    E1 = (27.1, 111.0)
    K = (YMOT, 136.95)
    mid = (-14.30, 61.3) if sg < 0 else (-8.0, 61.3)
    path = [
        ((0, 0), (-7, 42), 11.65, 4.0),
        ((-7.0, 42.0), mid, 4.0, 3.25),
        (mid, (-8, 93), 3.25, 4.25),
        ((-8, 93), K, 4.25, 4.15),
        ((0, 0), (16, 37), 10.0, 3.9),
        ((16, 37), (26, 76), 3.9, 4.1),
        ((26, 76), E1, 4.1, 5.45),
        ((0, 0), C, 7, 4.8),
        (C, (15.5, 37), 4.6, 3.6),
        ((-5.3, 47), (23.5, 63), 3.2, 3.9),
        ((-8, 93), (12.0, 77.0), 4.0, 3.25),
        ((-8, 93), D, 4.12, 5.45),
        (D, E1, 5.5),
        (E1, (39, 123), 5.5, 3.7),
        ((39, 123), (39, 131), 3.7, 4.0),
        ((39, 131), B, 4.0, 5.1),
        (K, A, 4.15, 5.1),
        (A, B, 4.6),
        (D, (-6, 120), 4.95, 4.0),
        ((-6, 120), A, 4.0, 4.3),
    ]
    g = organic(path, 3.33).intersection(sbox(-20, -13, 45, 150.6)).simplify(0.065)
    # leave open bore around the two gears, every tooth phase
    g = g.difference(sbox(3.25, 121.4, 36.75, 133.8).buffer(0.6))

    return g, [
        (0, 0, 7.25),
        (*C, 1.65),
        (*D, 2.2),
        (*E1, 2.2),
        (*K, 1.4),
        (*A, 1.65),
        (*B, 1.65),
    ]


def crankprofile():
    a, bp, L, r = elbow(0)
    p = tuple(bp[1:])
    k = organic(
        [
            ((0, 0), p, 8.5, 6.1),
            ((0, 0), (-10.5, -19), 8, 4.7),
            ((0, 0), (0, -19), 7, 5),
            ((-10.5, -19), (0, -19), 4.7),
        ],
        3.1,
    )
    return k, [(0, 0, 4.015), (*p, 3.025), (-10.5, -19, 1.65), (0, -19, 1.65)]


def arm(H):
    a, bp, L, r = elbow(0)
    reducer(H)
    carriage(H)
    k, hc = crankprofile()
    for sg, tag in [(-1, "I"), (1, "O")]:
        g, hh = sideprofile(sg)
        t = WU @ yz(15 if sg > 0 else -21)
        plate = slab(g, mat(), 6, hh)
        plate = cut(plate, [0, 0, (3.5 if sg > 0 else 2.5)], Z, 8, 5.0001)
        H.add(
            "U01" + tag,
            "U",
            t,
            plate,
            "肱骨" + ("外" if sg > 0 else "內") + "側承力板",
            "6061",
            AL,
            notes="軸承背面承肩開口 Ø14.50。外側另鏜 Ø16 H7 深5.00。與內圈座肩 Ø9.55 配對",
            section=(planar_face(g, hh), 6, hh),
        )
        for i, y in enumerate([1.0, 35.0]):
            H.bolt(
                "U01" + tag + "_B" + str(i + 1),
                "U",
                WU,
                [sg * 21, y, 147],
                sg * X,
                3,
                14,
                6,
                "S07",
                10,
            )
        bearing(H, "U02" + tag, "U", WU, [sg * 18.5, 0, 0], sg, "688ZZ")
        spacer(H, "U03" + tag, "E", WU, sg * 13.75, 0, 0, 8.10, 9.55, 4.5, "E45")
        for i, (y, z, d0, L0) in enumerate(
            [
                (-2.5, 32.25, 3, 12),
                (12.9, 111, 4, 12),
                (27.1, 111, 4, 12),
                (YMOT, 136.95, 2.5, 10),
            ]
        ):
            H.bolt(
                "U01" + tag + "_M" + str(i + 1),
                "U",
                WU,
                [sg * 21, y, z],
                sg * X,
                d0,
                L0,
                6,
                ["U21", "U10", "U10", "U18"][i],
                [8, 8, 8, 6.4][i],
            )
        sole(
            H,
            "E01" + tag,
            "E",
            WU @ yz(8.5 if sg > 0 else -11.5),
            k,
            3,
            hc,
            "肘屈伸雙片曲柄",
            TEAL,
            "E01",
            "7075",
        )
        for i, y in enumerate([-10.5, 0]):
            H.bolt(
                "E01" + tag + "_B" + str(i + 1),
                "E",
                WU,
                [sg * 11.5, y, -19],
                sg * X,
                3,
                10,
                3,
                "E02",
                7.7,
            )
    H.pin("E03", "E", WU, bp, X, 6, 23.2, 0, 3, 7, (8.5, 1.0, 6), 1)
    H.pin("E04", "E", WU, [0, 0, 0], X, 8, 42.1, 0, 4, 9, (9.55, 1.25, 8), 1)
    spacer(H, "E05", "E", WU, 0, 0, 0, 8.1, 11.5, 17.0, "E170", "6061")
    # Machined saddle. The pitch fork is squared to the elbow; its landing face is squared to the forearm.
    p5 = WF @ mat([0, 0, z5])
    qdd(H, "J5", p5, 5, "E", "F")
    # flange 200..206; top screw heads z206..209; boss end parallel to the elbow.
    flange = Point(0, 0).buffer(22.9, quad_segs=42)
    flange = flange.union(
        unary_union([Point(x, y).buffer(3.92, quad_segs=16) for x, y in RS5back])
    ).simplify(0.06)
    fl = slab(flange, mat(Z * 200), 6)
    inv = np.linalg.inv(UF)
    boss = axes(inv) * cub(-8.5, 8.5, -16.0, 4.0, -36, -14, 2.25, X)
    boss = boss & box([0, 0, 224.9], [80, 80, 38])
    fl += boss
    for sg in [-1, 1]:
        for y in [-10.5, 0.0]:
            fl = cut(fl, at(inv, [sg * 4.65, y, -19]), inv[:3, 0], 1.5, 7.71)
    fl = holes(fl, [(x, y, 203) for x, y in RS5back], Z, 1.65)
    fl = holes(fl, [(x, y, 218) for x, y in RS5back], Z, 3.32, 24.0)
    H.add(
        "E02",
        "E",
        WF,
        fl,
        "肘與旋前軸異角轉接座",
        "7075",
        BRONZE,
        notes="兩組非平行基準，M3 通孔對準 38.5 節圓，叉端側攻深7.7",
    )
    for i, (x, y) in enumerate(RS5back):
        H.bolt("E02_B" + str(i + 1), "E", WF, [x, y, 206], Z, 3, 12, 6, "J5_M", 10)


def planar_face(g, hh):
    s = poly2(g)
    for x, y, r in hh:
        s -= b.Pos(float(x), float(y)) * b.Circle(float(r))
    return s
