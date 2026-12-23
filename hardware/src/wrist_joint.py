# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Original two-leg parallel push-pull differential. Shaft coordinates relative to W in mm.
The hand carries the terminal ball studs. Their centre distances drive the two instrumented screws."""

import math

import build123d as b
import numpy as np
import wrist_math as wr
from core import (
    AL,
    BRONZE,
    DARK,
    GUN,
    PT,
    SNOW,
    STEEL,
    TEAL,
    box,
    cub,
    cut,
    cyl,
    holes,
    loc,
    organic,
    orient,
    poly2,
    slab,
    xz,
    yz,
)
from digits import TOPS
from drive import RS5out, RS5pins
from geometry import WF, WG, F, X, Y, Z, at, mat, v, z5
from wrist_math import B_W, COL, DEFAULT, GUIDE_X, RAILS, WX, WY


def add_screw(
    H,
    ref,
    M,
    owner,
    axis,
    pt,
    od,
    L,
    eng,
    limit,
    into,
    obj,
    title,
    sku,
    style="AX",
    note="",
    color=STEEL,
):
    # shoulder fastener. p marks underside; the smooth journal is part of the grip.
    p = M @ mat(pt, orient(axis))
    H.screws.append(
        dict(
            id=ref,
            type=style + f"_M{od:g}x{L:g}",
            owner=owner,
            seat=at(M, pt),
            head_dir=M[:3, :3] @ axis,
            grip=L - eng,
            engage=eng,
            limit=limit,
            margin=limit - eng,
            into=into,
            notes=note,
        )
    )
    H.add(
        ref,
        owner,
        p,
        obj,
        title,
        "SCM",
        color,
        code=sku,
        process="車銑",
        notes=note,
        role="fastener",
    )


def socket(s, d, z, dep):
    return s - b.Pos(0, 0, z - dep) * b.extrude(
        b.RegularPolygon(d / math.sqrt(3), 6), amount=dep + 0.2
    )


def metacarpal(m):
    # Machined palm carrier; the finger cage and all three pillar datums are invariant.
    q = cub(-14.0, 18.8, -21.975, 15.275, -24.0, -16.0, 2.6)
    q -= cub(-6.55, 6.55, -14.9, 7.15, -25.0, -15.0, 2.65)
    q = holes(q, [(x, y, 0) for x, y in TOPS], Z, 1.35)
    # Inner cheeks meet the transported X axis on two replaceable bushings.
    for sg in (-1, 1):
        u = sg * 9.25
        g = organic([((0.0, 0.0), (0.0, -17.0), 4.75, 5.4)], 1.0)
        q += slab(g, yz(u - 2.0), 4.0, [(0.0, 0.0, 3.01)])
    # Integral side lugs let the droplinks act close to the palm plane.
    x, y, z = DEFAULT[:3]
    off = y - 4.35
    for sg in (-1, 1):
        q += cub(
            8.55,
            17.45,
            min(sg * 3.65, sg * off),
            max(sg * 3.65, sg * off),
            -13.1,
            -1.1,
            1.3,
            Y,
        )
        q += cub(
            9.9,
            17.45,
            min(sg * 3.65, sg * 6.75),
            max(sg * 3.65, sg * 6.75),
            -16.6,
            -5.0,
            0.9,
            Y,
        )
        q = cut(q, [x, sg * (off - 2.8), z], Y, 2.0, 5.62)
    m.add(
        "H02",
        "H",
        WG,
        q,
        "雙耳掌根與偏轉叉座",
        "7075",
        BRONZE,
        notes="原掌柱基準。中心穿線。兩軸套孔 Ø6.02。兩外側 M4 通孔有效壁長5.35，沿 Y 同線貫穿中空區，前後分別配球頭。",
    )


def pivot(m):
    # Universal cross. Primary Y is continuous, second X is split to avoid cross-drilling an axle.
    q = cub(-6.95, 6.95, -5.25, 5.25, -4.55, 4.55, 0.83, X)
    q = cut(q, [0, 0, 0], Y, 2.51)
    for sg in (-1, 1):
        q = cut(q, [sg * 5.00, 0, 0], X, 1.50, 3.92)
    m.add(
        "Q01",
        "W",
        WG,
        q,
        "雙軸萬向十字心",
        "SCM",
        PT,
        notes="主軸 Ø5 穿通，兩側攻 M3，有效深3.9。兩個分銷不得與貫穿軸相交。",
    )
    for sg, label in [(-1, "A"), (1, "B")]:
        m.add(
            "Q02" + label,
            "H",
            WG,
            cyl([9.25 * sg, 0.0, 0.0], X, 4.0, 3.0, 2.025),
            "偏轉銅套",
            "Cu",
            BRONZE,
            code="Q02",
            process="車削",
            role="bearing",
            notes="4×6×4 薄套，壓入後整孔",
        )
        # head Ø6.6 x1.7. 4.40 shoulder. 3.5 engaged.
        stud = (
            cyl(-2.20 * Z, Z, 4.4, 2.0)
            + cyl(0.85 * Z, Z, 1.7, 3.1)
            + cyl(-6.15 * Z, Z, 3.5, 1.5)
        )
        stud = socket(stud, 2.0, 1.7, 1.21)
        add_screw(
            m,
            "Q03" + label,
            WG,
            "W",
            X * sg,
            [sg * 11.35, 0.0, 0.0],
            3,
            7.9,
            3.5,
            3.90,
            "Q01",
            stud,
            "偏轉肩銷",
            "Q03",
            note="Ø4 軸肩長4.40，端牙 M3×3.5，配 Q02。端面低頭",
        )
        m.add(
            "Q04" + label,
            "F",
            WG,
            cyl([0.0, sg * 12.55, 0.0], Y, 5.0, 3.5, 2.525),
            "屈伸銅套",
            "Cu",
            AL,
            code="Q04",
            process="車削",
            role="bearing",
            notes="5×7×5 兩只，與固定叉同軸",
        )
        m.add(
            "Q05" + label,
            "W",
            WG,
            cyl([0.0, sg * 7.65, 0.0], Y, 4.62, 3.55, 2.535),
            "腕心止推隔圈",
            "POM",
            DARK,
            code="Q05",
            process="車削",
        )
    m.pin(
        "Q06",
        "W",
        WG,
        [0.0, 0.0, 0.0],
        Y,
        5.0,
        30.40,
        0.0,
        2.5,
        5.5,
        (7.05, 1.0, 5.0),
        0,
    )


def spherical(m, tag, owner, T, pt, side, into):
    # Integral spherical stud with a six-flat socket accessed through the swaged cup.
    start = v(*pt) - side * Y * 4.35
    sh = (
        cyl(-2.50 * Z, Z, 5.0, 2.0)
        + cyl(1.5 * Z, Z, 3.0, 2.01)
        + cyl(0.33 * Z, Z, 0.66, 2.8)
    )
    sh += b.Pos(0, 0, 4.35) * b.Sphere(B_W)
    sh = socket(sh, 2.0, 8.08, 1.82)
    add_screw(
        m,
        tag,
        T,
        owner,
        side * Y,
        start,
        4.0,
        5.0,
        5.0,
        (5.35 if into == "H02" else 5.6),
        into,
        sh,
        "肩式球頭螺柱",
        "Q07",
        style="SPH",
        note="座面至球心4.35，球 Ø7.40，M4×5，組內旋壓滾封。實物做側向與拔脫試驗。",
        color=STEEL,
    )


def link(m, sg, tag):
    a, h, r = wr.transfer(0.0, 0.0, sg)
    label = "Q08" + tag
    spherical(
        m,
        "Q07" + tag + "D",
        "H",
        WG,
        [DEFAULT[0], sg * DEFAULT[1], DEFAULT[2]],
        sg,
        "H02",
    )
    spherical(m, "Q07" + tag + "U", "Slide" + tag, WF, h, sg, "N02" + tag)
    l = DEFAULT[5]
    g = organic(
        [
            ((0.0, 0.0), (0.0, 10.0), 4.87, 1.95),
            ((0.0, 10.0), (0.0, l - 10.0), 1.95),
            ((0.0, l - 10.0), (0.0, l), 1.95, 4.87),
        ],
        2.6,
    )
    sh = slab(g, xz(1.72), 3.44)
    for z in (0, l):
        sh -= b.Pos(0, 0, float(z)) * b.Sphere(B_W + 0.055)
    m.add(
        label,
        "Rod" + tag,
        WF @ mat(a, r),
        sh,
        "雙球頭推拉連桿",
        "SCM",
        AL,
        code="Q08",
        process="車銑",
        notes="孔心距45，兩端旋壓捕球。與 Q07 成組估價，球面間隙與擺角待量，須供應商認證。",
    )


def slider(m, sg, tag):
    a, h, r = wr.transfer(0.0, 0.0, sg)
    height = h[2]
    T = WF @ mat([0, 0, height])
    q = cub(-8.65, 6.80, 3.35, 19.65, -6.6, 6.6, 1.9)
    q += cub(5.0, 18.2, 3.18, 9.05, -4.42, 4.42, 1.42, Y)
    q = cut(q, [DEFAULT[3], 6.25, 0.0], Y, 2.0, 5.62)
    q = holes(q, [(GUIDE_X, y, 0) for y in RAILS], Z, 2.04)
    q = cut(q, [WX, WY, 0], Z, 2.52)
    if sg < 0:
        q = b.mirror(q, about=b.Plane.XZ)
    m.add(
        "N02" + tag,
        "Slide" + tag,
        T,
        q,
        "雙導柱青銅滑螺帽 " + tag,
        "Cu",
        BRONZE,
        process="車銑",
        notes="Ø5.04 為牙頂避讓，實際兩線 Tr5×2(P1) 右旋。M4 接頭側攻深 5.6。",
    )


def cradle(m):
    # One lower stationary yoke with tilted land for the original wrist point.
    beam = cub(-9.0, 7.85, -COL, COL, 13.5, 19.1, 1.5)
    beam = holes(
        beam, [(GUIDE_X, sg * y, 15.9) for sg in [-1, 1] for y in RAILS], Z, 2.01
    )
    # The rotating screw tips end 0.55 mm above the bridge.
    g = organic(
        [
            ((0.0, 0.0), (-1.0, 9.0), 5.40, 4.85),
            ((-1.0, 9.0), (-1.5, 15.0), 4.85, 5.80),
        ],
        2.01,
    )
    for sg in (-1, 1):
        t = np.linalg.inv(WF) @ WG @ xz(15.05 if sg > 0 else -10.05)
        beam += slab(g, t, 5.0, [(0, 0, 3.51)])
        for x in [-1.15, 5.10]:
            beam = cut(beam, [x, sg * (COL - 3.0), 16.30], Y, 1.25, 6.01)
    beam = holes(
        beam, [(GUIDE_X, sg * y, 15.9) for sg in [-1, 1] for y in RAILS], Z, 2.01
    )
    beam = holes(beam, [(WX, WY * sg, 22.7) for sg in [-1, 1]], Z, 2.90, 7.1)
    m.add(
        "R20",
        "F",
        WF,
        beam,
        "前臂下端雙叉與導柱座",
        "7075",
        TEAL,
        notes="屈伸孔配 Ø7 銅套，銅套間距 25.1。兩端導向及側攻牙，螺桿端距橫梁 0.55。",
    )


def powerwrist(m):
    pivot(m)
    cradle(m)
    base(m)
    station(m)
    frames(m)
    for sg, tag in [(-1, "A"), (1, "B")]:
        link(m, sg, tag)
        slider(m, sg, tag)
        power(m, sg, tag)


TOP = [(-10.0, 150.8), (9.4, 150.8)]
DOWN = [(-1.15, 16.30), (5.10, 16.30)]
MID = [(-1.95, 69.5), (8.95, 69.5)]
BOSS = [(-10.65, s * 10.75) for s in (-1, 1)] + [(11.75, 0.0)]


def base(m):
    q = cub(-14.3, 14.05, -COL, COL, z5 - 9.0, z5, 2.1)
    q = holes(q, [(x, y, z5) for x, y in RS5pins], Z, 2.16, 7.4)
    q = cut(q, [0, 0, z5], Z, 4.62)
    for j, (x, y) in enumerate([p for p in RS5out if abs(p[1]) > 2]):
        q = cut(q, [x, y, z5], Z, 2.2)
        q = cut(q, [x, y, z5 - 9.0], Z, 3.75, 4.0)
        m.bolt(
            "R01_B" + str(j + 1),
            "F",
            WF,
            [x, y, z5 - 7.0],
            -Z,
            4,
            10,
            7.0,
            "J5_O",
            3.5,
            "SH",
            "孔底剩餘 0.50，留意三銷",
        )
    for sg in [-1, 1]:
        for x, z in TOP:
            q = cut(q, [x, sg * (COL - 3.05), z], Y, 1.50, 6.11)
    m.add(
        "R01",
        "F",
        WF,
        q,
        "旋前端雙梁法蘭",
        "6061",
        BRONZE,
        notes="前後共4×M3 深6.10。RS05 Ø19 銷圈 3 孔讓位深3.7。背側入頭沉孔 Ø7.5 深2。",
    )


def countersink(q, pt, axis, d):
    x = (d + 0.25) / 2
    height = {2.5: 2.5, 3: 3.0}[d] - x
    q = cut(q, pt, axis, x)
    return q - loc(np.asarray(pt) - axis * (height - 0.25) / 2, axis) * b.Cone(
        x, x + height + 0.25, height + 0.25
    )


def station(m):
    # Upper motor carrier clears both thrust stacks for assembly from above.
    u = cub(-13.6, 14.7, -COL, COL, 79.0, 81.50, 2.3)
    t = cub(-13.6, 14.7, -COL, COL, 67.0, 72.0, 4.45)
    gap = cub(-18.0, -7.6, -5.0, 5.0, 66.0, 83.0, 3.4)
    t = t - gap
    u = u - gap
    for sg, tag in [(-1, "A"), (1, "B")]:
        u = cut(u, [WX, sg * WY, 80.0], Z, 3.60)
        for j, k in enumerate([-1, 1]):
            p = v(WX + k * 7.5, sg * WY, 79.0)
            u = countersink(u, p, -Z, 2.5)
            m.bolt(
                "W11_" + tag + str(j + 1),
                "F",
                WF,
                p,
                -Z,
                2.5,
                4,
                2.5,
                "J6" + tag + "_M",
                2.0,
                "CS",
                "頭部不得突出，裝前量 M2.5 有效深度 ≥1.5 mm",
            )
        # Radial guide and opposed thrust sets.
        t = cut(t, [WX, sg * WY, 70.0], Z, 4.005)
        m.add(
            "W14" + tag,
            "F",
            WF,
            cyl([WX, sg * WY, 69.5], Z, 4.93, 4.0, 3.03),
            "螺桿徑向襯套",
            "Cu",
            BRONZE,
            code="W14",
            process="車削",
            role="bearing",
            notes="Ø6.06 ×8，壓入後量，端部不得突出止推面",
        )
        for x, z in MID:
            t = cut(t, [x, sg * (COL - 2.95), z], Y, 1.25, 5.91)
        for j, k in enumerate(RAILS):
            t = cut(t, [GUIDE_X, sg * k, 68.825], Z, 2.01, 3.67)
            m.add(
                "N01" + tag + str(j + 1),
                "F",
                WF,
                cyl([GUIDE_X, sg * k, 42.0], Z, 56.80, 2.0),
                "滑帽導向軸",
                "SCM",
                AL,
                code="N01",
                process="研磨",
                notes="Ø4 h6×56.8，壓座配對珩磨。與座配合暫採固持膠。",
            )
    for i, (x, y) in enumerate(BOSS, 1):
        u = cut(u, [x, y, 81.0], Z, 1.38)
        t = cut(t, [x, y, 69.59], Z, 1.25, 4.84)
        m.add(
            "W12_" + str(i),
            "F",
            WF,
            cyl([x, y, 75.5], Z, 7.0, 2.57, 1.4),
            "馬達座定長隔套",
            "6061",
            AL,
            code="W12",
            process="車削",
            notes="Ø2.8×5.14×7，配磨三顆等高",
        )
        m.bolt(
            "W11_S" + str(i),
            "F",
            WF,
            [x, y, 81.5],
            Z,
            2.5,
            14,
            9.5,
            "W13",
            4.82,
            "SH",
            "套筒長7；W13 有效牙須實測",
        )
    m.add(
        "W11",
        "F",
        WF,
        u,
        "雙驅動薄座",
        "7075",
        BRONZE,
        notes="2× Ø7.2，底面4×M2.5 90°沉座，厚2.50",
    )
    m.add(
        "W13",
        "F",
        WF,
        t,
        "雙止推承台",
        "7075",
        AL,
        notes="Ø8 襯套孔，內緣走線槽寬10，兩側各2× M2.5 深5.90。上方3×M2.5 深4.82，導柱盲孔自下方深3.65",
    )


def axial(m, T, ref, z, side, owner):
    for i, (h, r, ri, t, group, c, w) in enumerate(
        [
            (0.7, 6.90, 3.0, 1.40, owner, BRONZE, 1.1),
            (2.50, 6.6, 3.45, 2.16, owner, GUN, 1.4),
            (4.30, 7.0, 3.125, 1.40, "F", STEEL, 1.2),
        ]
    ):
        zz = z + h if side > 0 else z + 5 - h
        m.add(
            ref + "_" + str(i),
            group,
            T,
            cyl(Z * zz, Z, t, r, ri),
            "F6-14M 止推軸承 " + ["軸圈", "球列占位", "座圈"][i],
            "BUY",
            c,
            w,
            "F6-14M" if i == 0 else "F6-14M_SUB",
            "外購" if i == 0 else "組內",
            "6×14×5，內部分割暫估。按方向成對裝配、實配預隙。",
            "bearing",
        )


def power(m, sg, tag):
    from geartrain import dshape

    ZM = 81.5
    ref = "J6" + tag
    owner = "Nut" + tag
    T = WF @ mat([WX, sg * WY, 0])
    R = T @ mat(Z * ZM)
    q = (
        cyl(Z * 9.5, Z, 19.0, 10.0)
        + cyl(Z * 36.7, Z, 35.4, 9.95)
        + cyl(Z * 56.95, Z, 5.1, 10.25)
    )
    q += cyl(-1.5 * Z, Z, 3.0, 3.5)
    q = cut(q, -Z, Z, 2.04, 5.0)
    q = holes(q, [v(x, 0, 1.0) for x in (-7.5, 7.5)], Z, 1.25, 2.02)
    # Reserve connector aperture and keyed mating cable on the medial side.
    q += cub(-13.0, -6.0, -7.1, 7.1, 54.5, 59.50, 0.6, X)
    m.add(
        ref + "_M",
        "F",
        R,
        q,
        "NFP Ø20 編碼減速馬達 " + tag,
        "BUY",
        DARK,
        63.0,
        "NFP156",
        "外購",
        "GM20-180-EN，12 V 156:1。機身含尾部59.5、尾蓋 Ø20.50。接頭方位、長度與 M2.5 方向待對樣。",
        "drive",
    )
    m.add(
        ref + "_O",
        owner,
        R,
        dshape(2.0, 1.50, -10.5, -3.5) + cyl(-3.25 * Z, Z, 0.5, 2.0),
        "Ø4 D軸",
        "BUY",
        AL,
        1.0,
        "NFP156_SUB",
        "組內",
        "D槽長7，抽驗長度10.5±0.5",
        "drive",
    )
    plug = cub(-18.0, -13.0, -6.90, 6.90, 54.70, 59.30, 0.7, X)
    m.add(
        ref + "_P",
        "F",
        R,
        plug,
        "PH2.0 六位線端預留",
        "BUY",
        SNOW,
        1.0,
        "NFP156_SUB",
        "組內",
        "14×5×4.6，插拔需先拆側蓋及法蘭。",
        "plug",
    )
    m.anchors.append([ref + "P", "F", at(R, [-18.0, 0.0, 57.0]), -F[:, 0]])
    axial(m, T, "N03" + tag + "L", 62.0, 1, owner)
    axial(m, T, "N03" + tag + "U", 72.0, -1, owner)
    # One-piece right hand screw with blind D socket. Axial bearing load bypasses motor gearbox.
    hub = cyl(Z * ((19.65 + 58.0) / 2), Z, 58.0 - 19.65, 2.5)
    hub += cyl(Z * 67.5, Z, 19.0, 3.0) + cyl(Z * 77.61, Z, 1.22, 5.6)
    hub -= dshape(2.035, 1.535, 70.0, 79.0)
    hub = cut(hub, Z * 78.02, Z, 2.08, 1.04)
    m.add(
        "N04" + tag,
        owner,
        T,
        hub,
        "微型雙線動力螺桿",
        "SCM",
        STEEL,
        code="N04",
        process="車銑",
        notes="Tr5×2(P1) 右牙雙線，有效段19.65~58，細牙 M6×0.5 於58~62。軸頸 Ø6，D 槽放電成型，實測軸長、端隙和相位。",
    )
    nut = cyl(Z * 60.0, Z, 4.0, 5.6, 3.0)
    for sg2 in (-1, 1):
        nut -= box([sg2 * 6.5, 0, 60.0], [3.0, 14.0, 5.0])
    m.add(
        "N05" + tag,
        owner,
        T,
        nut,
        "細牙止推鎖帽",
        "SCM",
        BRONZE,
        code="N05",
        process="車削",
        notes="M6×0.5，厚4，對邊10，實配後防鬆與記號線",
    )


def frames(m):
    # paired flat milled rails, divergent motor window and lower oval.
    l, r = DOWN
    a, c = MID
    u, w = TOP
    lines = [
        (l, r, 3.28),
        (l, (-0.3, 37.0), 3.28, 2.65),
        (r, (8.8, 36.0), 3.28, 2.45),
        ((-0.3, 37.0), a, 2.65, 3.7),
        ((8.8, 36.0), c, 2.45, 3.7),
        ((-0.45, 41.0), (8.6, 33.0), 2.05),
        (a, c, 3.70),
        (a, (-7.7, 84.0), 3.7, 3.65),
        (c, (14.15, 83.0), 3.7, 3.55),
        ((-7.7, 84.0), (-10.5, 115.0), 3.65, 3.15),
        ((-10.5, 115.0), u, 3.15, 4.1),
        ((14.15, 83.0), (12.95, 115.0), 3.55, 3.15),
        ((12.95, 115.0), (12.75, 141.0), 3.15, 3.32),
        ((12.75, 141.0), w, 3.32, 4.10),
        (u, w, 4.10),
    ]
    g = organic(lines, 2.15)
    th = 2.5
    hh = [(x, z, 1.375) for x, z in DOWN + MID] + [(x, z, 1.625) for x, z in TOP]
    outline = poly2(g)
    for x, z, d in hh:
        outline -= b.Pos(x, z) * b.Circle(d)
    for sg, tag in [(-1, "A"), (1, "B")]:
        side = COL + th
        f = WF @ xz(side if sg > 0 else -COL)
        p = slab(g, mat(), th)
        for i, (x, z, d) in enumerate(hh):
            size = 2.5 if i < 4 else 3
            p = countersink(p, v(x, z, 0 if sg > 0 else th), -sg * Z, size)
            m.bolt(
                "R02" + tag + "_B" + str(i + 1),
                "F",
                WF,
                [x, sg * side, z],
                sg * Y,
                size,
                8,
                th,
                ["R20", "W13", "R01"][i // 2],
                [6.0, 5.9, 6.1][i // 2],
                "CS",
                "90° 平頭僅落在外側，雙片沉頭方向相反",
            )
        m.add(
            "R02" + tag,
            "F",
            f,
            p,
            "前臂分岔梁 " + tag,
            "7075",
            TEAL if sg < 0 else AL,
            process="板件 CNC",
            notes="厚 2.50。DXF 是孔底直徑，朝外另製 4×M2.5及2×M3 90° 沉孔。",
            section=(outline, th, hh),
        )
