# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
from arm import bearing, planar_face, spacer
from core import AL, BRONZE, PT, cub, cut, holes, organic, slab, yz
from drive import RS5out, RS5pins, pushrod, servo
from geometry import A6, B6, C6, WF, X, Y, Z, mat, wrist, z5, z6
from shapely.geometry import box as sbox


def fore_profile():
    p = (0, z6)
    ap = (10, 139)
    lines = [
        (p, (-9, 86), 7.45, 3.95),
        ((-9, 86), (-17.5, 140), 3.95, 4.75),
        ((-17.5, 140), (-3.4, 140), 4.75, 4.7),
        ((-3.4, 140), ap, 4.7, 5.12),
        (p, (11.2, 84), 6.8, 3.6),
        ((11.2, 84), ap, 3.6, 5.12),
        ((11.2, 84), (-13, 112), 2.85, 3.5),
        ((-13, 112), ap, 3.2, 4.7),
        ((-9, 86), (5, 68), 2.95, 3.65),
    ]
    g = organic(lines, 3.1).intersection(sbox(-25, 35, 19, 144.17))
    return g, [(0, z6, 4.20), (*ap, 2.02), (-17.5, 140, 1.65), (-3.4, 140, 1.65)]


def wristframe(H):
    pushrod(H, "J6", WF, wrist)
    servo(H)
    # mount RS05 through the same plate as both forearm blades
    flange = cub(-16.5, 16.5, -21.8, 16.5, 148.5, 155.5, 4.75)
    flange += cub(-9.5, 9.5, -21.8, 0.3, 133.5, 148.8, 2.3, X)
    flange = holes(flange, [(x, y, 155) for x, y in RS5pins], Z, 2.16, 6.8)
    flange = cut(flange, [0, 0, 155.5], Z, 4.6, 8.02)
    for i, (x, y) in enumerate([p for p in RS5out if abs(p[1]) > 2]):
        flange = cut(flange, [x, y, 144.5], Z, 2.2)
        gr = 7 if y > 0 else 22
        H.bolt(
            "F01_B" + str(i + 1),
            "F",
            WF,
            [x, y, z5 - gr],
            -Z,
            4,
            gr + 3,
            gr,
            "J5_O",
            3.5,
            notes="限深量規，3.5 上限，驗後試鎖",
        )
    for sg in [-1, 1]:
        flange = holes(
            flange, [(sg * 6, -17.5, 140), (sg * 6, -3.4, 140)], X, 1.5, 7.02
        )
    H.add(
        "F01",
        "F",
        WF,
        flange,
        "旋前端座與銷孔",
        "6061",
        BRONZE,
        notes="正面對 3 定位銷開 Ø4.32 避讓，4 支 M4，側面各 2 支 M3",
    )
    g, hh = fore_profile()
    for sg, t in [(-1, "I"), (1, "O")]:
        T = WF @ yz(9.5 if sg > 0 else -14)
        plate = slab(g, mat(), 4.5, hh)
        plate = cut(plate, [0, z6, (2.5 if sg > 0 else 2.0)], Z, 5, 4.0001)
        H.add(
            "F02" + t,
            "F",
            T,
            plate,
            "前臂" + ("內" if sg < 0 else "外") + "側承力板",
            "6061",
            AL,
            notes="手腕軸孔 Ø8.40，外側另銑 Ø10 H7 深 4.00",
            section=(planar_face(g, hh), 4.5, hh),
        )
        for i, y in enumerate([-17.5, -3.4]):
            H.bolt(
                "F02" + t + "_B" + str(i + 1),
                "F",
                WF,
                [14 * sg, y, 140],
                sg * X,
                3,
                10,
                4.5,
                "F01",
                7,
            )
        bearing(H, "F03" + t, "F", WF, [12 * sg, 0, z6], sg, "623ZZ")
        spacer(H, "F04" + t, "F", WF, sg * 6.8, 10, 139, 4.08, 6.85, 5.4, "F54", "POM")
        spacer(H, "W01" + t, "W", WF, sg * 8.9, 0, z6, 3.05, 4.9, 2.2, "W22")
    H.pin("F05", "F", WF, A6, X, 4, 28.2, 0, 2, 5, (6, 0.7, 4), 1)
    H.pin("W02", "W", WF, B6, X, 4, 15.85, 0, 2, 4, (6.3, 0.7, 4), 1)
    H.pin("W03", "W", WF, C6, X, 3, 28.15, 0, 1.6, 4.5, (4.9, 0.6, 4), 1)
    # one milled block. Relieved face follows the rotating 19.2mm horn.
    w = cub(-7.8, 7.8, -5.8, 19.8, 39.5, 51.4, 4.1, X)
    w -= cub(-3.28, 3.28, 8, 26, 37, 55)
    w -= cub(-5.15, 5.15, 6.8, 27, 48.40, 54)
    w = cut(w, C6, X, 1.51)
    w = cut(w, B6, X, 2.015)
    tongue = cub(-12.6, 12.6, 12.05, 14.55, 5.6, 33, 1.8, Y) + cub(
        -8, 8, 12.05, 14.55, 31, 42
    )
    tongue = cut(tongue, [0, 0, 0], Y, 10.75)
    w += tongue
    w -= cub(-3.28, 3.28, 8, 26, 37.6, 48)
    for i, (x, z) in enumerate([(x, z) for x in (-10.25, 10.25) for z in (8.3, 29.0)]):
        w = cut(w, [x, 13.25, z], Y, 1.1, 4.5)
        H.bolt(
            "W04_S" + str(i + 1),
            "W",
            WF,
            [x, 14.55, z],
            Y,
            2,
            5,
            2.5,
            "J7_M",
            3,
            "LOW",
            notes="先量實體外殼 M2 有效深度，再選墊片",
        )
    H.add(
        "W04",
        "W",
        WF,
        w,
        "橈尺偏擺座兼掌屈伺服托架",
        "6061",
        PT,
        notes="整料銑削，兩側鏜孔，中央叉槽自後方進刀，根部需清角",
    )
