# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Thorax, lumbar unit and pelvic ring. B03 fixed axes. Positive yaw about Z.
Hip rotors at ±122 mm share axes with the original hip centres at ±85 mm."""

import numpy as np
from core import (
    AL,
    BRONZE,
    DARK,
    ORANGE,
    PT,
    STEEL,
    TEAL,
    Model,
    circ,
    cub,
    cut,
    cyl,
    holes,
    organic,
    slab,
    xz,
    yz,
)
from drive import RS0back, RS0out, RS3back, RS3out, cpart, qdd
from geometry import X, Y, Z, about, at, mat, rx, ry, rz, v
from shapely.geometry import Point
from shapely.geometry import box as sbox
from shapely.ops import unary_union
from shoulder import shoulder, sole

LUM = v(0, 4, 1082)
PITCH = v(0, -34, 1191)
HIP = v(85, 9, 900)
YM = mat([0, 4, 957], rx(180))
RL = mat([0, 10.5, 1082], np.column_stack((X, Z, -Y)))
PTCH = mat([-7.5, -34, 1191], np.column_stack((Y, -Z, -X)))
Ri = circ(22.5, 8, 45)
Ro = circ(41.5, 8, 22.5)


def spin(q):
    # angles yaw, roll, thoracic pitch, left/right hip pitch
    a, bp, c, d, e = q
    m = about(LUM, rz(a))
    n = m @ about(LUM, ry(bp))
    o = n @ about(PITCH, rx(c))
    return dict(
        PI=mat(),
        LY=m,
        LR=n,
        BASE=o,
        HL=about(HIP, rx(d)),
        HR=about(HIP * v(-1, 1, 1), rx(e)),
    )


def hip(H, sg):
    tag = "L" if sg > 0 else "R"
    j = "P" + tag
    own = "H" + tag
    t = mat([122 * sg, 9, 900], np.column_stack((Y, -Z * sg, -X * sg)))
    qdd(H, j, t, 3, "PI", own)
    # fixed 7mm ilium, shoulders to superior bearing shelf
    u = mat([119.5 * sg, 9, 900], np.column_stack((Y, Z * sg, X * sg)))
    g = Point(0, 0).buffer(53.9, quad_segs=64)
    g = g.union(
        organic(
            [
                ((-25 * sg, 42), (-27 * sg, 78), 10.5, 8),
                ((25 * sg, 42), (27 * sg, 78), 10.5, 8),
                ((-27 * sg, 78), (27 * sg, 78), 8),
            ],
            3.5,
        )
    )
    # world Y and Z profile, extruded +X or -X
    g = g.union(
        organic(
            [
                ((-30, -31), (-31, -62), 11, 8),
                ((30, -31), (31, -62), 11, 8),
                ((-31, -62), (31, -62), 7.5),
            ],
            3.5,
        )
    )
    g = (
        g.union(sbox(-34, 73, 34, 83))
        .intersection(sbox(-56, -70, 56, 83))
        .simplify(0.06)
    )
    tm = np.linalg.inv(u) @ t
    holes1 = [(*at(tm, [x, y, 0])[:2], 2.2) for x, y in RS3back]
    from shapely.affinity import scale

    if sg < 0:
        g = scale(g, xfact=1, yfact=-1, origin=(0, 0))
    holes1 += [(y - 9, 78 * sg, 2.2) for y in (-19, 6, 34)]
    holes1 += [(y, sg * (-62), 2.2) for y in (-31, 31)]
    sole(
        H,
        j + "_01",
        "PI",
        u,
        g,
        7,
        holes1 + [(0, 0, 37.5)],
        "髂翼雙肋承台 " + tag,
        TEAL,
    )
    for i, (x, y, r) in enumerate(holes1[:8]):
        H.bolt(j + "_01B" + str(i + 1), "PI", u, [x, y, 7], Z, 4, 14, 7, j + "_M", 8)
    for i, (x, y, r) in enumerate(holes1[8:11]):
        H.bolt(j + "_01U" + str(i + 1), "PI", u, [x, y, 7], Z, 4, 18, 7, "P01", 13)
    for i, (x, y, r) in enumerate(holes1[11:13]):
        H.bolt(
            j + "_01D" + str(i + 1), "PI", u, [x, y, 7], Z, 4, 18, 7, "P09" + tag, 13
        )
    # rotating cup adapter with outboard leg interface, accessible at neutral
    st = cyl([0, 0, -5.5], Z, 11, 23, 5)
    st = holes(st, [(x, y, 0) for x, y in RS3out], Z, 2.2)
    H.add(
        j + "_02", own, t, st, "髖輸出隔環", "6061", BRONZE, code="PH02", process="車銑"
    )
    g = organic(
        [
            ((0, 0), (15, -35), 22, 8),
            ((0, 0), (-15, -35), 22, 8),
            ((-15, -35), (15, -35), 8),
        ],
        4,
    )
    h = [(*at(tm, [x, y, 0])[:2], 2.20) for x, y in RS3out]
    if sg < 0:
        g = scale(g, xfact=1, yfact=-1, origin=(0, 0))
    h += [(y, sg * (-35), 2.75) for y in [-15, 0, 15]]
    sole(
        H,
        j + "_03",
        own,
        u @ mat(Z * 13.5),
        g,
        8,
        h + [(0, 0, 5)],
        "髖俯仰接口 " + tag,
        AL,
    )
    for i, (x, y, r) in enumerate(h[:6]):
        H.bolt(j + "_03B" + str(i + 1), own, u, [x, y, 21.5], Z, 4, 24, 19, j + "_O", 6)


def pelvis(H):
    for sg in [1, -1]:
        hip(H, sg)
    qdd(H, "T1", YM, 0, "PI", "LY")
    # top pelvic deck RU66 on 10mm edge. Motor on pillars under it.
    m = mat([0, 4, 0])
    shelf = Point(0, 0).buffer(51.5, quad_segs=56)
    cols = [(sg * 48, ts * 34) for sg in [-1, 1] for ts in [-1, 1]]
    for sg in [1, -1]:
        land = sbox(97, -30, 119.5, 36) if sg > 0 else sbox(-119.5, -30, -97, 36)
        shelf = unary_union(
            [
                shelf,
                land,
                organic(
                    [
                        ((sg * 37, -26), (sg * 105, -22), 13, 8),
                        ((sg * 37, 26), (sg * 105, 29), 14, 7),
                        ((sg * 46, 0), (sg * 104, 2), 7, 5),
                        ((sg * 48, -34), (sg * 48, 34), 7.7),
                    ],
                    4,
                ),
            ]
        )
    shelf = (
        shelf.buffer(4)
        .buffer(-4)
        .intersection(sbox(-119.5, -54, 119.5, 54))
        .simplify(0.055)
    )
    plate = slab(
        shelf,
        mat(Z * 973),
        10,
        [(0, 0, 37)] + [(x, y, 2.0) for x, y in Ro] + [(x, y, 2.25) for x, y in cols],
    )
    for sg in [-1, 1]:
        plate = holes(
            plate, [(sg * 113, y - 4, 978) for y in (-19, 6, 34)], X, 2, 13.02
        )
    H.add(
        "P01",
        "PI",
        m,
        plate,
        "骨盆上環與薦骨台",
        "6061",
        AL,
        notes="承座 Ø74 內緣。同面銑平，外圈八孔及兩端各三孔攻 M4。",
    )
    base = organic(
        [
            ((-48, -34), (48, -34), 8.5),
            ((-48, 34), (48, 34), 8.5),
            ((-48, -34), (48, 34), 7),
            ((48, -34), (-48, 34), 7),
            *(((sg * 48, -34), (sg * 48, 34), 7.8) for sg in [-1, 1]),
        ],
        4,
    )
    base = (
        unary_union([base, sbox(-22, -22, 22, 22)]).buffer(2).buffer(-2).simplify(0.06)
    )
    hb = [(x, -y, 1.65) for x, y in RS0back]
    sole(
        H,
        "P02",
        "PI",
        m @ mat(Z * 898.5),
        base,
        6.5,
        hb + [(0, 0, 8.0)] + [(x, y, 2.2) for x, y in cols],
        "薦骨驅動底板",
        TEAL,
    )
    for i, (x, y, _) in enumerate(hb):
        H.bolt("P02_B" + str(i + 1), "PI", m, [x, y, 898.5], -Z, 3, 10, 6.5, "T1_M", 4)
    for i, (x, y) in enumerate(cols):
        q = cyl([x, y, 939], Z, 68, 6)
        for z in [911, 967]:
            q = cut(q, [x, y, z], Z, 2, 12.01)
        H.add(
            "P03_" + str(i),
            "PI",
            m,
            q,
            "薦骨隔柱",
            "6061",
            STEEL,
            code="P03",
            process="車削",
            notes="隔柱兩端 M4 深 12",
        )
        H.bolt(
            "P03_T" + str(i), "PI", m, [x, y, 983], Z, 4, 20, 10, "P03_" + str(i), 12
        )
        H.bolt(
            "P03_D" + str(i),
            "PI",
            m,
            [x, y, 898.5],
            -Z,
            4,
            16,
            6.5,
            "P03_" + str(i),
            12,
        )
    # RU66 rotating inner and counterbored outer. Bores simplified at major diameter.
    outer = cyl(Z * 990.5, Z, 15, 47.5, 34.5)
    outer = holes(outer, [(x, y, 991) for x, y in Ro], Z, 2.25)
    outer = holes(outer, [(x, y, 995.8) for x, y in Ro], Z, 4, 4.4)
    cpart(
        H,
        "P04O",
        "PI",
        m,
        outer,
        "RU66 外圈及埋頭孔",
        322.0,
        STEEL,
        "RU66",
        "bearing",
        "對照 35×95×15、83/45 節圓；安裝面及潤滑孔待進料檢查",
    )
    inner = cyl(Z * 990.5, Z, 15, 32.5, 17.5)
    inner = holes(inner, [(x, y, 991) for x, y in Ri], Z, 2.0)
    cpart(H, "P04I", "LY", m, inner, "RU66 內圈", 236.0, BRONZE, "RU66_SUB", "bearing")
    cpart(
        H,
        "P04S",
        "LY",
        m,
        cyl(Z * 990.5, Z, 14, 34.4, 32.6),
        "RU66 滾道示意",
        62.0,
        DARK,
        "RU66_SUB",
        "bearing",
    )
    for i, (x, y) in enumerate(Ro):
        H.bolt("P04B" + str(i + 1), "PI", m, [x, y, 993.6], Z, 4, 18, 10.6, "P01", 10)
    # Two dowels and replaceable grommets let motor transfer torque without locating torso axially.
    sp = cyl(Z * 961, Z, 8, 26, 4.6)
    sp = holes(sp, [(x, -y, 961) for x, y in RS0out], Z, 1.65)
    sp = holes(sp, [(x, 0, 961) for x in (-20, 20)], Z, 2.5)
    H.add(
        "P05",
        "LY",
        m,
        sp,
        "腰轉向輸入盤",
        "6061",
        PT,
        process="車銑",
        notes="兩 Ø5 定位銷孔配合待壓裝小樣",
    )
    for i, (x, y) in enumerate(RS0out):
        H.bolt("P05B" + str(i + 1), "LY", m, [x, -y, 965], Z, 3, 12, 8, "T1_O", 5)
    sp = cyl(Z * 978, Z, 10, 28.7, 7)
    sp = holes(sp, [(x, y, 978) for x, y in Ri[::2]], Z, 2.2)
    sp = holes(sp, [(x, 0, 978) for x in (-20, 20)], Z, 4.55)
    H.add("P06", "LY", m, sp, "交叉滾子內圈下盤", "6061", AL, process="車銑")
    for i, (x, y) in enumerate(Ri[::2]):
        H.bolt("P06B" + str(i + 1), "LY", m, [x, y, 973], -Z, 4, 18, 10, "P04I", 15)
    for sg in [1, -1]:
        suf = "L" if sg > 0 else "R"
        H.add(
            "P07" + suf,
            "LY",
            m,
            cyl([sg * 20, 0, 969.5], Z, 25, 2.5),
            "Ø5×25 驅動銷",
            "SCM",
            STEEL,
            code="P07",
            process="標準件",
        )
        H.add(
            "P08" + suf,
            "LY",
            m,
            cyl([sg * 20, 0, 978], Z, 10, 4.55, 2.6),
            "浮動聯軸套",
            "PU",
            ORANGE,
            code="P08",
            process="車削",
            notes="OD9.1 ID5.2 90A PU，壓縮遲滯實測",
        )
        # Separate fixture feet below both hip housings. Four accessible vertical holes per side.
        k = mat([sg * 92, 9, 0], rz(0 if sg > 0 else 180))
        boot = organic(
            [
                ((21, -31), (21, 31), 8),
                ((21, -31), (-14, -31), 7.6),
                ((21, 31), (-14, 31), 7.6),
                ((-14, -31), (-14, 31), 7),
                ((21, -31), (-14, 31), 4.0),
            ],
            3.0,
        ).intersection(sbox(-25, -41, 27.5, 41))
        sh = slab(
            boot, mat(Z * 832), 12, [(x, y, 3.25) for x in (-14, 7) for y in (-31, 31)]
        )
        sh = holes(sh, [(21, y, 838) for y in (-31, 31)], X, 2, 13.01)
        H.add(
            "P09" + suf,
            "PI",
            k,
            sh,
            "髖下固定架接腳 " + suf,
            "6061",
            AL,
            code="P09",
            notes="台架限定，與腿模組不可共裝",
        )


def spine(H):
    qdd(H, "T2", RL, 3, "LY", "LR")
    qdd(H, "T3", PTCH, 3, "LR", "BASE")
    # Axial cap of RU66, inboard screws inserted from below before cap is lowered.
    k = mat([0, 4, 0])
    q = cyl(Z * 1003, Z, 10, 28.75)
    q = holes(q, [(x, y, 1003) for x, y in Ri[1::2]], Z, 2.2)
    q = holes(q, [(x, 9, 1003) for x in (-9, 9)], Z, 2.2)
    q = holes(q, [(x, 9, 1000.1) for x in (-9, 9)], Z, 3.95, 4.21)
    H.add(
        "L01",
        "LY",
        k,
        q,
        "交叉滾子內圈上帽",
        "6061",
        PT,
        process="車銑",
        notes="由底部鎖 L02 後再裝內圈，外圈自由",
    )
    for i, (x, y) in enumerate(Ri[1::2]):
        H.bolt("L01_B" + str(i + 1), "LY", k, [x, y, 1008], Z, 4, 18, 10, "P04I", 15)
    for i, x in enumerate([-9, 9]):
        H.bolt("L01_V" + str(i + 1), "LY", k, [x, 9, 1002.2], -Z, 4, 16, 5.8, "L02", 12)
    T = mat([0, 18, 1082]) @ xz(0)
    g = (
        Point(0, 0)
        .buffer(54.0, quad_segs=56)
        .union(
            organic(
                [
                    ((-14, -72), (-27, -39), 8, 10),
                    ((14, -72), (27, -39), 8, 10),
                    ((-14, -71), (14, -71), 9),
                ],
                5,
            )
        )
        .buffer(4)
        .buffer(-4)
        .intersection(sbox(-55, -74, 55, 55))
        .simplify(0.045)
    )
    a = slab(g, mat(), 10, [(x, z, 2.2) for x, z in RS3back] + [(0, 0, 37.5)])
    a = holes(a, [(x, -68, 5) for x in (-9, 9)], Y, 2, 12.01)
    H.add(
        "L02", "LY", T, a, "腰側傾環座", "6061", AL, notes="底面 M4 深12，先與 L01 結合"
    )
    for i, (x, z) in enumerate(RS3back):
        H.bolt("L02B" + str(i + 1), "LY", T, [x, z, 0], -Z, 4, 16, 10, "T2_M", 8, "LOW")
    # posterior spine attached to side flexion output. Describes a single continuous machined plate.
    t = mat([0, 29.5, 1082]) @ xz(0)
    sp = cyl([0, 16.5, 0], Y, 12, 22.5, 5)
    sp = holes(sp, [(x, 0, z) for x, z in RS3out], Y, 2.2)
    H.add(
        "L03",
        "LR",
        mat(Z * 1082),
        sp,
        "腰側傾間隔法蘭",
        "6061",
        BRONZE,
        code="L03",
        process="車銑",
    )
    g = organic(
        [
            ((0, 0), (-17, 60), 21.0, 6.8),
            ((0, 0), (15, 57), 20.3, 6.6),
            ((-17, 60), (-6, 132), 6.8, 7.25),
            ((15, 57), (-6, 96), 6.6, 8.3),
            ((-6, 96), (-6, 132), 8.0),
            ((-17, 60), (15, 57), 4.05),
            ((-14, 36), (13, 66), 3.2),
        ],
        5.0,
    )
    hs = (
        [(x, z, 2.2) for x, z in RS3out]
        + [(0, 0, 5)]
        + [(-6, z, 2.2) for z in (95, 109, 123)]
    )
    sole(H, "L04", "LR", t, g, 7, hs, "胸腰後脊橋", TEAL)
    for i, (x, z) in enumerate(RS3out):
        H.bolt("L04B" + str(i + 1), "LR", t, [x, z, 0], -Z, 4, 24, 19, "T2_O", 6)
    for i, z in enumerate((95, 109, 123)):
        H.bolt("L04V" + str(i + 1), "LR", t, [-6, z, 0], -Z, 4, 16, 7, "L05", 10)
    # Upper pitch axis; crown ties through three screws in the rear edge
    k = mat([-10, -34, 1191]) @ yz(0)
    g = (
        Point(0, 0)
        .buffer(54.0, quad_segs=62)
        .union(sbox(42, -24, 56.5, 24))
        .buffer(3)
        .buffer(-3)
        .simplify(0.055)
    )
    a = slab(g, mat(), 8, [(x, -y, 2.2) for x, y in RS3back] + [(0, 0, 37.5)])
    a = holes(a, [(51.5, z, 4) for z in (-14, 0, 14)], X, 2, 10.01)
    H.add("L05", "LR", k, a, "胸腰俯仰承環", "6061", AL, notes="後緣橫攻三個 M4 深10")
    for i, (x, z) in enumerate(RS3back):
        H.bolt("L05B" + str(i + 1), "LR", k, [x, -z, 8], Z, 4, 14, 8, "T3_M", 8)
    # shoulder bulkhead starts at 5.5, ends at x=17.5
    sp = cyl([0, 0, 6.5], Z, 13, 22.5, 5.0)
    sp = holes(sp, [(x, -y, 0) for x, y in RS3out], Z, 2.2)
    H.add(
        "L06",
        "BASE",
        mat([-7.5, -34, 1191]) @ yz(0),
        sp,
        "胸腰俯仰輸出隔環",
        "6061",
        BRONZE,
        process="車銑",
    )


def chest(H):
    # Both sagittal plates share shoulder holes and transverse links. The right plate ends above pitch shell.
    pairs = [(-17, 1280), (43, 1280), (-17, 1252), (43, 1252)]
    ties = [(-45, 1278), (14, 1258), (-26, 1328), (33, 1353)]
    wings = [(-54, 1266), (38, 1266), (-54, 1295), (38, 1295)]
    tp = [
        ((-54, 1266), (-54, 1295), 7.2),
        ((38, 1266), (38, 1295), 7),
        ((-54, 1295), (-26, 1328), 7.6, 7),
        ((-26, 1328), (-1, 1390), 6.4, 8),
        ((38, 1295), (33, 1353), 7.0, 7),
        ((33, 1353), (23, 1391), 7.4, 7.4),
        ((-3, 1390), (23, 1390), 9),
        ((-26, 1328), (33, 1353), 5.0, 5.7),
        ((33, 1353), (-4, 1390), 5.05),
        ((-54, 1295), (-17, 1280), 6.5, 8.5),
        ((-17, 1280), (38, 1295), 7.3, 7.2),
        ((-26, 1328), (38, 1295), 5.2, 7.1),
        ((-17, 1252), (43, 1252), 7.6, 8.35),
        ((-17, 1252), (-17, 1280), 8.15, 8.25),
        ((43, 1252), (43, 1280), 7.65, 8.2),
        ((-17, 1252), (-54, 1266), 7.7, 6.9),
        ((43, 1252), (-17, 1280), 5.6, 7.8),
        ((-54, 1266), (-17, 1280), 6.5, 8.3),
        ((14, 1258), (43, 1252), 7, 8),
        ((-45, 1278), (-54, 1266), 6.1, 7.4),
        ((-45, 1278), (-17, 1280), 5.45, 7.7),
        ((43, 1280), (38, 1295), 7.6, 7.7),
    ]
    pitch = [
        ((-34, 1191), (-54, 1266), 22.0, 7.5),
        ((-34, 1191), (43, 1252), 21.0, 8.1),
        ((-17, 1252), (-34, 1191), 8.1, 21.0),
        ((-17, 1252), (1, 1224), 6, 7),
    ]
    for sg, tag in [(1, "L"), (-1, "R")]:
        tr = mat([5.5 if sg > 0 else -17.5, 0, 0]) @ yz(0)
        g = organic(tp + (pitch if sg > 0 else []), 4.1)
        g = (
            unary_union([g, sbox(-7, 1386, 29, 1398)])
            .intersection(sbox(-75, 1165, 67, 1398))
            .simplify(0.05)
        )
        if sg < 0:
            g = g.difference(Point(-34, 1191).buffer(56.25, quad_segs=92)).simplify(
                0.028
            )
        ph = (
            [(y, z, 3) for y, z in pairs]
            + [(y, z, 2.2 if sg > 0 else 2.0) for y, z in ties]
            + [(y, z, 1.68) for y, z in wings]
        )
        if sg == 1:
            ph += [(x - 34, 1191 - z, 2.2) for x, z in RS3out] + [(-34, 1191, 5.5)]
        o = slab(g, mat(), 12, ph)
        o = holes(o, [(y, 1391.5, 6) for y in (0, 20)], Y, 2.0, 13.02)
        H.add(
            "C01" + tag,
            "BASE",
            tr,
            o,
            "胸椎側板 " + tag,
            "6061",
            AL,
            notes="肩胛四孔 M6 貫穿，頸板 M4 深13，翼板孔 Ø3.36，右側四個橫向拉桿孔 M4",
        )
        if sg > 0:
            for i, (x, z) in enumerate(RS3out):
                H.bolt(
                    "C01_B" + str(i + 1),
                    "BASE",
                    tr,
                    [x - 34, 1191 - z, 12],
                    Z,
                    4,
                    30,
                    25,
                    "T3_O",
                    6,
                )
        for ix, (y, z) in enumerate(wings):
            H.bolt(
                "C02" + tag + "_B" + str(ix + 1),
                "BASE",
                mat(),
                [sg * 5.5, y, z],
                -sg * X,
                3,
                20,
                12,
                "C02" + tag + str(ix // 2 + 1),
                10,
                notes="左右胸壁合攏前先鎖肋弓",
            )
        for i, z in enumerate([1266.0, 1295.0]):
            # curved bifurcation against the measured section, section removed for scapular spacers
            g1 = organic(
                [
                    ((20, -54), (20, 38), 6.7),
                    ((20, -54), (35, -89), 6.2, 5.4),
                    ((35, -89), (69, -82), 5.4, 4.6),
                    ((69, -82), (96, -53), 4.6, 5.3),
                    ((96, -53), (59, -39), 5.3, 4.55),
                    ((20, -54), (59, -39), 5.4, 4.55),
                    ((35, -89), (59, -39), 3.0, 4.4),
                    ((59, -39), (64, 28), 4.55, 5.0),
                    ((64, 28), (46, 54), 5.0, 4.9),
                    ((46, 54), (20, 38), 4.9, 6.3),
                    ((64, 28), (20, -21), 4.8, 4.0),
                    ((20, 6), (46, 54), 3.4, 4.7),
                ],
                4.0,
            )
            if i == 1:
                # Reroute the posterior rib through the inner corridor under the RS04.
                g1 = organic(
                    [
                        ((20.0, -54.0), (20.0, 38.0), 6.7),
                        ((20.0, -54.0), (35.0, -89.0), 6.2, 5.4),
                        ((35.0, -89.0), (69.0, -82.0), 5.4, 4.6),
                        ((69.0, -82.0), (96.0, -53.0), 4.6, 5.3),
                        ((96.0, -53.0), (59.0, -39.0), 5.3, 4.55),
                        ((20.0, -54.0), (59.0, -39.0), 5.4, 4.55),
                        ((35.0, -89.0), (59.0, -39.0), 3.0, 4.4),
                        ((59.0, -39.0), (30.0, -13.0), 4.55, 4.4),
                        ((30.0, -13.0), (29.0, 29.0), 4.4, 4.5),
                        ((29.0, 29.0), (29.0, 48.0), 4.5),
                        ((29.0, 48.0), (46.0, 54.0), 4.50, 4.9),
                        ((29.0, 48.0), (20.0, 38.0), 4.5, 6.3),
                        ((20.0, -22.0), (30.0, -13.0), 4.5, 4.4),
                        ((20.0, 22.0), (29.0, 29.0), 4.5, 4.4),
                    ],
                    3.0,
                )
            g1 = g1.intersection(sbox(17.5, -105, 105, 72)).simplify(0.045)
            T = mat([0, 0, z], np.diag([sg, 1, sg]))
            wing = slab(
                g1,
                mat(-4 * Z),
                8,
                [
                    (35, -89, 1.6),
                    ((64 if i == 0 else 29), 28, 1.6),
                    (46, 54, 1.6),
                    (96, -53, 1.6),
                ],
            )
            wing = holes(wing, [(22.5, y, 0) for y in [-54, 38]], X, 1.5, 10.02)
            H.add(
                "C02" + tag + str(i + 1),
                "BASE",
                T,
                wing,
                "胸廓弓肋 " + tag,
                "6061",
                PT if i == 0 else AL,
                code="C02T" if i == 1 else "C02",
                notes="靠脊端側攻 M3 深10，四預留罩孔 Ø3.2",
            )
    for i, (y, z) in enumerate(ties):
        H.add(
            "C03_" + str(i),
            "BASE",
            mat(),
            cyl([0, y, z], X, 11.0, 6, 2.2),
            "胸橋隔環",
            "6061",
            BRONZE,
            code="C03",
            process="車削",
        )
        H.bolt(
            "C03_B" + str(i),
            "BASE",
            mat(),
            [17.5, y, z],
            X,
            4,
            30,
            23,
            "C01R",
            12,
            "LOW",
        )
    cap = cub(-19, 19, -8, 28, 1398, 1405, 4.0)
    cap = cut(cap, [0, 10, 1400], Z, 7.5)
    for sg in [-1, 1]:
        for y in (0, 20):
            cap = cut(cap, [sg * 11.5, y, 1400], Z, 2.2)
            H.bolt(
                "C04_" + str(sg + 1) + "_" + str(y),
                "BASE",
                mat(),
                [sg * 11.5, y, 1405],
                Z,
                4,
                16,
                7,
                "C01L" if sg > 0 else "C01R",
                13,
            )
    cap = holes(cap, [(x, y, 1401) for x in (-6, 6) for y in (-4, 24)], Z, 1.5)
    H.add(
        "C04",
        "BASE",
        mat(),
        cap,
        "頸托基面與線束穿孔",
        "6061",
        BRONZE,
        notes="Ø15 貫通，4-M3 頸部連接預留",
    )
    # The right scapula uses a common flat blank. No fictitious arm mass in the left-only configuration.
    tmp = Model()
    shoulder(tmp)
    md, q = tmp.catalog["S01"]
    t = mat([-83.5, 13, 1354]) @ yz(0)
    H.add(
        "C05",
        "BASE",
        t,
        q,
        "對側肩胛，預留右臂接口",
        "6061",
        TEAL,
        code="S01",
        process="板件 CNC",
        section=tmp.plates["S01"],
    )
    for i, (x, y) in enumerate(pairs):
        H.add(
            "C05_P" + str(i + 1),
            "BASE",
            mat(),
            cyl([-46.5, x, y], X, 58, 7.8, 3.25),
            "試架隔距套 58",
            "6061",
            STEEL,
            code="S01P",
            process="車削",
        )
        H.bolt(
            "C05_F" + str(i + 1),
            "BASE",
            mat(),
            [-83.5, x, y],
            -X,
            6,
            75,
            66,
            "C01R",
            12,
        )


def body(H):
    pelvis(H)
    spine(H)
    chest(H)
    for a in H.screws:
        if a["into"] == "TEST_BASE":
            a.update(
                into="C01L",
                limit=12,
                margin=1,
                notes="肩胛單獨試架改鎖胸椎左側板 M6 貫穿牙，後端剩 1 mm",
            )
