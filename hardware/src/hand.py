# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
import build123d as b
import numpy as np
from core import AL, BRONZE, INS, PT, SNOW, axes, cub, cut, cyl, holes, slab, xz
from digits import DIG, LENS, MOTOR, PILLARS, TOPS, base, initial
from drive import cpart
from geometry import WG, X, Y, Z, at, mat, rx, v
from shapely.geometry import Polygon
from shapely.geometry import box as sbox
from shoulder import sole


def mmgm(H, i):
    x, y = MOTOR[i]
    p = WG @ (mat([x, y, -65.8]) if i else mat([x, y, -40.0], rx(-90)))
    tag = f"M{i}"
    # 12SG-N20VA 12V, supplier option with rear wires. 26 mm body; conservative encoder keep-out.
    case = cub(-5.1, 5.1, -6, 6, 0, 9, 0.95)
    case += cub(-5.1, 5.1, -6, 6, 8.95, 26.0, 3.65)
    case += cub(-5.1, 8, -6.8, 6.8, 25.94, 32.0, 0.85)
    case += cub(3.6, 7.95, -4.8, 4.8, 31.9, 32.5, 0.35)
    case += cyl([0, 0, -0.35], Z, 0.7, 2)
    case = cut(case, [0, 0, -0.1], Z, 1.53, 1.51)
    for j, dy in enumerate([-4.5, 4.5]):
        case = cut(case, [0, dy, 0.5], Z, 0.8, 1.01)
        H.bolt(
            tag + "_B" + str(j),
            "H",
            p,
            [0, dy, -2.2],
            -Z,
            1.6,
            3,
            2.2,
            tag + "_M",
            1.0,
            notes="薄齒箱板，先驗 0.8 mm，鎖後空轉",
        )
    stem = cyl(Z * (-4.8), Z, 10.4, 1.5) - cub(1, 3, -2, 2, -10.2, -0.85)
    cpart(
        H,
        tag + "_M",
        "H",
        p,
        case,
        "E-S 12SG-N20VA-298-EN " + DIG[i] + "指 12 V",
        10.5,
        INS,
        "ES298",
        note="298:1 12V，後端線組和孔距為保留空間。編碼器規格須對實物。",
    )
    cpart(H, tag + "_D", "H", p, stem, "Ø3 D 軸", 0.5, BRONZE, "ES298_SUB")
    # Spool has a positive axial catch below and a D flat. Two tangential cord terminations.
    hub = cyl([0, 0, -7.3], Z, 6, 2.65)
    for dz in [-4.7, -9.9]:
        hub += cyl([0, 0, dz], Z, 0.8, 3.8)
    cutout = cyl([0, 0, -7.3], Z, 9, 1.53) - cub(1.035, 4, -4, 4, -14, -2)
    hub -= cutout
    hub = cut(hub, [3.1, 0, -9.9], Z, 0.41, 2)
    H.add(
        tag + "_R",
        "H",
        p,
        hub,
        "D 孔捲筒",
        "6061",
        BRONZE,
        code="H06",
        process="車銑",
        notes="節徑 5.90，Ø0.82 索尾孔；D 孔拉削或放電。底托止退，裝線後封尾",
    )
    H.anchors.append([tag + "P", "H", at(p, [5.25, 0, 32.5]), p[:3, 2]])


def handroot(H, flex=False):
    from wrist_joint import metacarpal

    metacarpal(H)
    # Plate, two prongs and cable guide below each geared motor
    g = (
        Polygon(
            [
                (-14.8, -14.8),
                (-0.65, -15.5),
                (0.23, -31.6),
                (9.65, -31.6),
                (18.4, -14.5),
                (18.4, 13.0),
                (11.0, 25.3),
                (-1.5, 26.3),
                (-14.85, 14.0),
            ]
        )
        .buffer(1.4)
        .buffer(-0.7)
    )
    hh = [(x, y, 1.35) for x, y in PILLARS]
    for x, y in MOTOR[1:]:
        hh.extend([(x, y, 2.15), (x, y - 4.5, 0.875), (x, y + 4.5, 0.875)])
    sole(H, "H03", "H", WG @ mat([0, 0, -68]), g, 2.2, hh, "四指馬達齒箱安裝隔板", AL)
    for i, (x, y) in enumerate(PILLARS):
        if i == 0:
            thumb_cage(H)
        col = cyl([x, y, -44.9], Z, 41.8, 2.65)
        for tip, sg in [(-24, -1), (-65.8, 1)]:
            col = cut(col, [x, y, tip + sg * 4.75], Z, 1.25, 9.51)
        if i:
            H.add(
                "H04_" + str(i),
                "H",
                WG,
                col,
                "掌骨隔柱，兩端攻 M2.5",
                "6061",
                BRONZE,
                code="H04",
                process="車削",
                notes="兩端深9.5",
            )
        H.add(
            "H05_" + str(i),
            "H",
            WG,
            cyl([x, y, -72.3], Z, 8.6, 2.65, 1.36),
            "捲筒隔套",
            "6061",
            AL,
            code="H05",
            process="車削",
        )
        H.bolt(
            "H04_T" + str(i),
            "H",
            WG,
            [*TOPS[i], -16],
            Z,
            2.5,
            14,
            8,
            "H04_" + str(i),
            8.5 if i == 0 else 9.5,
        )
        added = 2.0 if i in (1, 2) else 0.0
        H.bolt(
            "H04_U" + str(i),
            "H",
            WG,
            [x, y, -79.8 - added],
            -Z,
            2.5,
            20,
            14 + added,
            "H04_" + str(i),
            9.5,
            notes="穿過 H09 金屬耳及 H07，鎖至掌柱" if added else "",
        )
    for i in range(5):
        mmgm(H, i)


def hand(H, root_only=False, flex=False):
    handroot(H, flex)
    if root_only:
        return
    fingers(H)


def fork(up=0.0, lenstem=6.6):
    # distal cheeks. +Z extension points toward preceding link
    q = cyl([0, 0, up], Y, 9.2, 4.05, 1.015) + cub(
        -4.05, 4.05, -4.6, 4.6, up + 0.05, up + lenstem
    )
    q -= cub(-5, 5, -2.49, 2.49, up - 5, up + lenstem + 1)
    return cut(q, [0, 0, up], Y, 1.015)


def proximal():
    q = cyl([0, 0, 0], Y, 4.55, 3.95) + cub(-3.95, 3.95, -2.275, 2.275, -6.55, 0.05)
    return cut(q, [0, 0, 0], Y, 1.075)


def fingerpiece(L, end):
    # Joined tongue and fork leave the pin free to swing. Running surfaces opened after SLS.
    bot = -(L + 1) if end else -(L - 5.1)
    top = -5.1
    q = proximal()
    if end:
        cap = cub(-3.95, 3.95, -3.75, 3.75, -L - 3.95, top)
        cap = b.fillet(
            [k for k in cap.edges().filter_by(b.Axis.Y) if k.center().Z < -L], 2.85
        )
        q += cap
    else:
        q += cub(-3.95, 3.95, -4.6, 4.6, bot, top, 0.9)
        q += fork(-L)
    # cord tunnels, opening toward adjoining knuckle
    for sg in [-1, 1]:
        q += cub(sg * 4.5 - 1.62, sg * 4.5 + 1.62, -2.8, 2.8, bot, top, 0.75)
        q = cut(q, [sg * 4.5, 0, 0], Z, 0.83)
    if end:
        q = cut(q, [0, 0, -L - 1.45], Y, 0.80)
        # radial slot from tip to pull cord tails out
        q -= cub(-5.08, 5.08, -0.93, 0.93, -L - 6, -L - 0.62)
    return q, bot, top


def fingers(H):
    # base deck. Surface at -76.6; hold down with four shoulder columns installed from the underside
    outline = (
        Polygon(
            [
                (-15.40, -16.4),
                (-6.65, -19.56),
                (-0.25, -19.56),
                (1.5, -26.2),
                (10.0, -29.8),
                (18.4, -13.5),
                (18.4, 13.0),
                (10.3, 26.4),
                (-5.8, 26.4),
                (-15.55, 14.2),
                (-15.55, -4.0),
            ]
        )
        .buffer(1.4)
        .buffer(-0.9)
        .simplify(0.045)
    )
    floor = slab(outline, mat(Z * (-79.8)), 3.2, [(x, y, 1.36) for x, y in PILLARS])
    # Local underside rib bridges the finger roots and the thenar side.
    zone = (
        outline.intersection(sbox(-13.45, -24.0, 7.55, 25.58))
        .buffer(-1.2)
        .buffer(1.2)
        .simplify(0.035)
    )
    brace = slab(zone, mat(Z * (-81.10)), 1.55)
    brace = cut(brace, [*PILLARS[0], -80.6], Z, 2.92)
    # Open the narrow relief at the edge rather than leaving a 0.08 mm knife end.
    brace -= cub(-16.0, -10.60, -14.07, -8.23, -81.4, -79.55)
    floor += brace
    for i in range(5):
        rt = np.linalg.inv(WG) @ base(i)
        if i:
            floor += axes(rt) * fork(0.0, 7.4)
        for x in [-4.5, 4.5]:
            p = at(rt, [x, 0, 7.6])
            if i:
                floor = cut(floor, p, Z, 0.95, 8.35)
        # Cross holes reamed in knuckle. Pins held in outer cheek only.
        for j, L in enumerate(LENS[i]):
            tip = j == len(LENS[i]) - 1
            code = ("Tip" if tip else "Bone") + str(L).replace(".", "p")
            pp = initial(i, j)
            key = f"D{i}{j}"
            ref = f"D{i}{j}"
            sh, bot, top = fingerpiece(L, tip)
            H.add(
                ref + "_B",
                key,
                pp,
                sh,
                DIG[i] + "指第" + str(j + 1) + "節",
                "PA12",
                SNOW,
                code=code,
                process="SLS",
                notes="近端 Ø2.15 滑孔，叉端 Ø2.03 定位，索道兩孔 Ø1.66",
            )
            # glue pad on flat surface; full capture on both sides of cord hole
            pad = cub(-7.12, -6.12, -2.56, 2.56, bot + 0.35, top - 0.35, 0.42, X)
            H.add(
                ref + "_P",
                key,
                pp,
                pad,
                DIG[i] + "指摩擦墊",
                "PU",
                PT,
                code="Pad" + code,
                process="裁切黏接",
                role="pad",
                notes="1mm 高摩擦 PU 貼，實測摩擦係數",
            )
            H.add(
                ref + "_K",
                "H" if j == 0 else f"D{i}{j - 1}",
                pp,
                cyl([0, 0, 0], Y, 9, 1),
                "指軸 Ø2×9",
                "SS",
                BRONZE,
                code="PIN2x9",
                process="標準件",
                role="fastener",
                notes="研磨銷，外叉單側限位，關節需可自由轉動",
            )
    # Replaceable thenar bolster for the 20 mm gauge bar. Two practical contact patches.
    n = v(-0.55, 0, -np.sqrt(1 - 0.55**2))
    cp = v(-16.12, 0, -101) - 10 * n

    # join the land to thumb side. Use a single milled slope under both contact strips
    def zface(x):
        return cp[2] - (x - cp[0]) * n[0] / n[2]

    xs = [-12.54, -8.61]
    bottom = [(x, zface(x) + 1.3 / abs(n[2])) for x in xs]
    rib = slab(Polygon([*bottom, (xs[1], -79.5), (xs[0], -79.5)]), xz(8.15), 16.30)
    floor += rib
    for sg in [-1, 1]:
        # coplanar pressure-sensitive adhesive patches. Thickness 1.3 including adhesive
        tilt = np.column_stack((v(-n[2], 0, n[0]), Y, -n))
        p = WG @ mat(cp + sg * 6 * Y, tilt)
        H.add(
            "H08" + ("F" if sg < 0 else "B"),
            "H",
            p,
            cub(-1.75, 1.35, -1.95, 1.95, 0.0, 1.3, 0.5),
            "大魚際止滑墊",
            "PU",
            PT,
            code="H08",
            process="裁切黏接",
            role="pad",
            notes="1.3 含膠；沿圓棒切線定位",
        )
    # Extension stops act on the dorsal side, away from the flexion tendons.
    hbar = cub(7.12, 9.85, -17.8, 21.85, -98.15, -79.8, 1.4, X)
    hbar += cub(7.12, 13.1, -13.45, 13.40, -85.4, -79.8, 1.1, Z)
    # Integral ears on the palmar side of the nylon deck sit underneath the two existing column heads.
    tab = cub(9.25, 18.25, -12.75, 12.35, -81.80, -79.8, 2.6)
    tab = holes(tab, [(x, y, -80.8) for x, y in PILLARS[1:]], Z, 1.36, 3.0)
    hbar += tab
    hbar -= cub(5.8, 7.82, -25.0, 26.0, -81.45, -79.25)
    for j, y in enumerate([-7.15, 0.0, 7.15]):
        x = 10.95
        floor = cut(floor, [x, y, -78.2], Z, 1.36)
        hbar = cut(hbar, [x, y, -82.5], Z, 1.25, 5.41)
        H.bolt(
            "H09_B" + str(j + 1),
            "H",
            WG,
            [x, y, -76.6],
            Z,
            2.5,
            8,
            3.2,
            "H09",
            5.4,
            notes="先將掌背止擋鎖在 H07，裝妥調平後再合攏捲筒",
        )
    H.add(
        "H09",
        "H",
        WG,
        hbar,
        "掌背四指伸展承力擋面",
        "7075",
        BRONZE,
        process="CNC",
        notes="內側 X=7.12。上端內側退讓至 X7.82，兩側加厚 2 mm 耳板共用 H04_U1／U2 扣住掌柱。四指貼合需單獨研配；中立伸展時承力，屈曲可以離開擋面",
    )
    H.add(
        "H07",
        "H",
        WG,
        floor,
        "掌骨、索道及五組根部叉座",
        "PA12",
        SNOW,
        process="SLS",
        notes="掌骨根部加厚 1.30，內側開口避開薄刃，正側腹板延至 X7.55。根部索孔 1.90。孔口及指根叉銷須後加工",
    )


def thumb_cage(H):
    # Transverse 380:1 winder and thumb fixed prongs move root 30 mm toward wrist
    q = cub(-15.1, -3.9, -19.7, -17.5, -65.8, -24, 0.7, Y)
    q += cub(-14.05, -6.35, -21.1, -15.85, -33.35, -24)
    q += cub(-14.0, -6.0, -17.7, -7.9, -55.4, -48, 0.8, X) + cub(
        -14.0, -6.0, -17.7, -7.9, -65.8, -53.0, 0.85, X
    )
    q += cub(-16.18, -3.78, -30.15, -17.6, -49.8, -46.25, 0.7, Y)
    q = cut(q, [-9.5, -18.6, -40.0], Y, 2.15)
    q = holes(q, [(-9.5, -18.6, z) for z in [-44.5, -35.5]], Y, 0.875)
    q = cut(q, [*TOPS[0], -28.25], Z, 1.25, 8.51)
    q = cut(q, [*PILLARS[0], -61.05], Z, 1.25, 9.51)
    rel = np.linalg.inv(WG) @ base(0)
    q += axes(rel) * fork(0.0, 7.6)
    for x in [-4.5, 4.5]:
        q = cut(q, at(rel, [x, 0, 8.0]), rel[:3, 2], 0.86, 5.9)
    H.add(
        "H04_0",
        "H",
        WG,
        q,
        "對掌馬達承座與拇指叉",
        "6061",
        PT,
        process="CNC",
        notes="上端 M2.5 深8.5、下端深9.5，拇指馬達橫置，驅動索由捲筒向下。",
    )
