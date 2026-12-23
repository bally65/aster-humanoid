# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
import build123d as b
import numpy as np
from core import (
    AL,
    BRONZE,
    PT,
    STEEL,
    TEAL,
    circ,
    cub,
    cut,
    cyl,
    holes,
    organic,
    poly2,
    slab,
    xz,
    yz,
)
from drive import RS0back, RS0out, RS4fixed, RS4out, RS4pins, bigpitch, qdd
from geometry import SU, WU, S, X, Y, Z, at, mat, rz, v, y2, y3, z3
from shapely.geometry import Point
from shapely.geometry import box as sbox

J1 = mat([76, 21, 1354]) @ yz(0)
J2 = mat(v(S[0], y2, S[2]), np.column_stack((Z, X, Y)))
J3 = WU @ mat(v(0, y3, z3), rz(90))


def sole(H, key, owner, M, g, th, hh, title, col=AL, code=None, matl="6061"):
    s = poly2(g)
    for x, y, r in hh:
        s = s - b.Pos(float(x), float(y)) * b.Circle(float(r))
    H.add(
        key,
        owner,
        M,
        b.extrude(s, amount=th, dir=(0, 0, 1)),
        title,
        matl,
        col,
        code=code,
        process="板件 CNC",
        section=(s, th, hh),
    )


def shoulder(H):
    bigpitch(H)
    qdd(H, "J2", J2, 0, "SP", "SA")
    qdd(H, "J3", J3, 0, "SA", "U")
    # wall fixture ring + branching scapular yoke in one datum
    foot = [(-30, -74), (30, -74), (-30, -102), (30, -102)]
    outer = Point(8, 0).buffer(58.5, quad_segs=90)
    link = organic(
        [
            ((-31, -31), (-30, -102), 9.0, 9.0),
            ((32, -32), (30, -102), 9.0, 9.0),
            ((-30, -102), (30, -102), 9, 9),
            ((-30, -74), (27, -48), 6, 5),
            ((30, -74), (-4, -49), 7, 4),
        ],
        3.6,
    )
    g = outer.union(link).buffer(3.2).buffer(-3.2).simplify(0.04)
    m = mat([75.5, 13, 1354]) @ yz(0)
    hs = (
        [(x + 8.0, y, 2.25) for x, y in RS4fixed]
        + [(x, y, 3.3) for x, y in foot]
        + [(8.0, 0, 42.0)]
    )
    sole(H, "S01", "BASE", m, g, 8, hs, "肩胛承重環與平台接口", TEAL)
    for i, (x, y) in enumerate(RS4fixed):
        H.bolt(
            "S01_B" + str(i + 1),
            "BASE",
            m,
            [x + 8.0, y, 8],
            Z,
            4,
            12,
            8,
            "J1_M",
            5,
            "LOW",
            "前蓋盲孔取手冊最小 5 mm，留 1 mm",
        )
    for i, (x, y) in enumerate(foot):
        H.add(
            "S01_P" + str(i + 1),
            "BASE",
            m,
            cyl([x, y, -29], Z, 58, 7.8, 3.25),
            "試架隔距套 58",
            "6061",
            STEEL,
            code="S01P",
            process="車削",
        )
        H.bolt(
            "S01_F" + str(i + 1),
            "BASE",
            m,
            [x, y, 8],
            Z,
            6,
            75,
            66,
            "TEST_BASE",
            15,
            notes="穿 58 套筒與 8mm 底板，鎖入試架 M6 鋼牙",
        )
    mm = J1
    ss = [(a, c, 2.7) for a, c in RS4out]
    sp = cyl([0, 0, 6.5], Z, 13, 24.0, 9.0)
    sp = holes(sp, [(x, y, 0) for x, y, r in ss], Z, 2.7)
    sp = holes(sp, [(x, y, 1.8) for x, y in RS4pins], Z, 3.08, 3.62)
    H.add(
        "S02",
        "SP",
        mm,
        sp,
        "肩前舉法蘭墊環",
        "6061",
        BRONZE,
        process="車銑",
        notes="PCD36 9 孔，3×Ø6.16 深3.60 讓銷，鎖固靠九支螺栓預緊",
    )
    g = organic(
        [
            ((0, 0), (28, 14), 23.6, 6.2),
            ((0, 0), (28, -14), 23.6, 6.2),
            ((32, 14), (32, -14), 7.0),
            ((27, 14), (32, 14), 6.2),
            ((27, -14), (32, -14), 6.2),
        ],
        3.0,
    )
    g = (
        g.simplify(0.04)
        .union(sbox(29, -19, 36, 19))
        .intersection(sbox(-27, -29, 36, 29))
    )
    k = mat([89, 21, 1354]) @ yz(0)
    sh = slab(g, mat(), 8, ss + [(0, 0, 8.5)])
    sh = holes(sh, [(x, y, 8) for x, y, r in ss], Z, 4.45, 3.0)
    sh = holes(sh, [(30.5, z, 5) for z in (-13, 0, 13)], X, 2, 11.01)
    H.add(
        "S03",
        "SP",
        k,
        sh,
        "肩後懸臂側板",
        "7075",
        AL,
        notes="後緣另攻 M4 三孔，M5 沉頭台階深 1.5，朝外",
    )
    for i, (x, y, _) in enumerate(ss):
        H.bolt(
            "S03_B" + str(i + 1),
            "SP",
            k,
            [x, y, 6.5],
            Z,
            5,
            25,
            19.5,
            "J1_O",
            6.5,
            notes="沉台承壓面以下貫穿 6.5+13，餘 1.0",
        )
    # xz on rear y=58.5..63
    k = mat([0, 61.5, 1354]) @ xz(0)
    p = [(152 + b, a) for a, b in RS0back]
    g = organic(
        [
            ((94, 14), (138.565, 13.435), 5.8, 5.5),
            ((94, -14), (138.565, -13.435), 5.8, 5.5),
            ((94, -14), (94, 14), 6.5),
            ((94, -13), (139, -13), 4.5),
            ((139, -13), (165.435, -13.435), 5.6),
            ((139, 13), (165.435, 13.435), 5.6),
            ((139, -13), (139, 13), 5),
            ((165.435, -13.435), (165.435, 13.435), 5.6),
            ((139, -13), (165, 13), 3.7),
        ],
        4.0,
    )
    g = g.intersection(sbox(88, -25, 173, 25)).simplify(0.055)
    sole(
        H,
        "S04",
        "SP",
        k,
        g,
        4.5,
        [(94, t, 2.2) for t in [-13, 0, 13]] + [(x, y, 1.65) for x, y in p],
        "肩外展後橋板",
        PT,
    )
    for i, z in enumerate([-13, 0, 13]):
        H.bolt("S04_L" + str(i + 1), "SP", k, [94, z, 0], -Z, 4, 12, 4.5, "S03", 11)
    for i, (x, y) in enumerate(p):
        H.bolt(
            "S04_B" + str(i + 1),
            "SP",
            k,
            [x, y, 0],
            -Z,
            3,
            8,
            4.5,
            "J2_M",
            4,
            notes="後蓋孔深須實測",
        )
    # Plate in the upper frame. The offset from pitch axis to axial axis is deliberate.
    top = z3 + 52
    h = top + 3.25
    pj = WU @ xz(y2 - 5)
    A = np.linalg.inv(pj) @ J2
    pat = [at(A, [x, y, 0])[:2] for x, y in RS0out]
    g = organic(
        [
            ((SU[0], SU[2]), (-8, h), 18.5, 5.5),
            ((SU[0], SU[2]), (8, h), 18.5, 5.5),
            ((-9, h), (9, h), 5.5),
        ],
        4.5,
    )
    g = g.intersection(sbox(-30, top, 31, 270))
    sole(
        H,
        "S05",
        "SA",
        pj,
        g,
        4.5,
        [(x, y, 1.65) for x, y in pat]
        + [(-7, h, 1.65), (7, h, 1.65), (*SU[[0, 2]], 5)],
        "外展至肱骨轉軸前板",
        AL,
    )
    for i, (x, y) in enumerate(pat):
        H.bolt("S05_B" + str(i + 1), "SA", pj, [x, y, 4.5], Z, 3, 8, 4.5, "J2_O", 5)
    p3 = [(-y, x + y3) for x, y in RS0back]
    topblock = cub(-17.3, 17.3, 0.0, 35.5, top, top + 6.5, 2.25)
    topblock = holes(topblock, [(x, y, top) for x, y in p3], Z, 1.65)
    topblock = holes(topblock, [(x, 5.5, h) for x in (-7, 7)], Y, 1.5, 11.02)
    H.add("S06", "SA", WU, topblock, "肱骨上承台", "6061", PT, notes="前側雙 M3 深11")
    for i, (x, y) in enumerate(p3):
        H.bolt(
            "S06_B" + str(i + 1), "SA", WU, [x, y, top + 6.5], Z, 3, 10, 6.5, "J3_M", 4
        )
    for i, x in enumerate([-7, 7]):
        H.bolt("S06_F" + str(i + 1), "SA", pj, [x, h, 4.5], Z, 3, 12, 4.5, "S06", 11)
    # J3 bottom landing. Two lateral inspection pilots are deliberately offset from the output holes
    pa = [(-y, x + y3) for x, y in circ(13.5, 6, 60)]
    t = 8
    z = z3 - t / 2
    side = [1.0, 35.0]
    land = cub(-15, 15, -3, 39, z3 - t, z3, 1.12)
    land = holes(land, [(x, y, z) for x, y in pa], Z, 1.65)
    land = cut(land, [0, y3, z], Z, 4.75)
    for sg in [-1, 1]:
        land = holes(land, [(sg * 10, y, z) for y in side], X, 1.5, 10.01)
    H.add("S07", "U", WU, land, "上臂固定梁", "6061", BRONZE, notes="兩端各雙 M3 深10")
    for i, (x, y) in enumerate(pa):
        H.bolt("S07_B" + str(i + 1), "U", WU, [x, y, z3 - t], -Z, 3, 12, t, "J3_O", 5)
    return side
