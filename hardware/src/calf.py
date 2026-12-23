# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Two screw drives in the calf, one parallel differential ankle and a universal support."""

import build123d as b
from core import (
    AL,
    BRONZE,
    DARK,
    GUN,
    STEEL,
    TEAL,
    box,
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
from drive import RS5back, RS5out, RS5pins
from geartrain import dshape
from geometry import X, Y, Z, at, mat, v
from kin import A_BACK, A_R, A_Z, LINK, A, calcankle
from lower import anklemotor, motorpack, pmetal, stock
from shapely.geometry import Polygon
from shoulder import sole
from wrist_joint import add_screw, socket

GUIDES = [(-13.0, -22.4), (0.5, -24.3)]


# Shaft relative to a neutral series-mounted ball cup. Guide slots run on the anterior face only.
def F10(m, key, T, h, sg, sp):
    for j, (lo, ro, ri, t, wt, g, c) in enumerate(
        [
            (0.0, 8.90, 5.0, 1.52, 1.90, sp, BRONZE),
            (1.56, 8.62, 5.35, 2.38, 1.63, sp, GUN),
            (3.98, 9.0, 5.10, 1.52, 1.81, "Sh", STEEL),
        ]
    ):
        z = h + lo + t * 0.5 if sg > 0 else h + 5.5 - lo - t * 0.5
        stock(
            m,
            key + str(j),
            g,
            cyl(Z * z, Z, t, ro, ri),
            "F10-18M " + ["軸圈", "球列佔位", "座圈"][j],
            wt,
            "F10-18M" + ("_SUB" if j else ""),
            c,
            "bearing",
            "EZO 10×18×5.5，Da≤13.2，da≥14.8。內部分界為示意。",
            T,
        )


def jack(m, sg, tag):
    R = anklemotor(sg)
    T = mat(R[:3, 3] * v(1, 1, 0))
    sp = "S" + tag
    sl = "B" + tag
    # Powered hub is independent from the shaft thrust path. End clearance is intentional.
    plate = cyl(-4.50 * Z, Z, 9.0, 15.95)
    plate = holes(plate, [(x, y, 0.0) for x, y in RS5pins], Z, 2.15, 7.25)
    plate -= dshape(4.035, 3.20, -9.2, -2.0)
    for j, (x, y) in enumerate([p for p in RS5out if abs(p[1]) > 2]):
        plate = cut(plate, [x, y, 0.0], Z, 2.19)
        plate = cut(plate, [x, y, -9.0], Z, 3.65, 4.0)
        m.bolt(
            "G02" + tag + "_" + str(j),
            sp,
            R,
            [x, y, -7.0],
            -Z,
            4,
            10,
            7.0,
            "AN" + tag + "_O",
            3.5,
        )
    pmetal(
        m,
        "G02" + tag,
        sp,
        plate,
        "踝驅 05 浮動輪轂",
        BRONZE,
        "SCM",
        "Ø8 D 孔深 7，平面距3.20，孔位依馬達。軸上端留0.60 mm。",
        "車銑",
        R,
        "G02",
    )
    sh = cyl(Z * ((236.0 + 344.0) * 0.5), Z, 108.0, 6.0) + cyl(359.5 * Z, Z, 31.0, 5.0)
    sh += b.Rot(0, 0, 90.0 - sg * 21.5) * dshape(4.0, 3.15, 375.0, 388.4)
    pmetal(
        m,
        "G03" + tag,
        sp,
        sh,
        "踝滾珠螺桿端加工",
        STEEL,
        "SCM",
        "SFU01204-4 配對，滾道 Ø12 佔位 108 mm，導程4。頂頸 Ø10×31，369~375 M10×0.75，Ø8端 D 切面長13.40。",
        "配對研磨",
        T,
        "G03",
    )
    pmetal(
        m,
        "G04" + tag,
        sp,
        cyl(Z * 346.5, Z, 5.0, 7.8, 5.02),
        "止推墊環",
        STEEL,
        "SCM",
        "緊靠螺桿肩，與 F10 軸圈接觸面研磨。",
        "車削",
        T,
        "G04",
    )
    F10(m, "G05" + tag + "D", T, 349.0, 1, sp)
    F10(m, "G05" + tag + "U", T, 363.5, -1, sp)
    q = cyl(372.0 * Z, Z, 6.0, 8.2, 5.0)
    for a in [-1, 1]:
        q -= box([a * 8.5, 0, 372.0], [2.0, 20.0, 8.0])
    pmetal(
        m,
        "G06" + tag,
        sp,
        q,
        "軸承預緊鎖帽",
        BRONZE,
        "SCM",
        "M10×0.75，厚6，對邊15。預緊實配，做鬆脫標記。",
        "車削",
        T,
        "G06",
    )
    pmetal(
        m,
        "G07" + tag,
        "Sh",
        cyl(359.0 * Z, Z, 8.94, 6.25, 5.03),
        "短徑向滑套",
        BRONZE,
        "Cu",
        "壓入後整孔至 10.06，外 12.5，避開兩端止推座圈。",
        "車削",
        T,
        "G07",
    )
    for j, (x, y) in enumerate(GUIDES):
        stock(
            m,
            "G08" + tag + str(j),
            "Sh",
            cyl(v(sg * x, y, 295.0), Z, 130.0, 2.5),
            "Ø5 雙導桿",
            20.0,
            "G08",
            AL,
            "part",
            "硬鉻研磨，Ø5×130。暫設上下座固持，須量直線度與平行度。",
            T,
        )
    h = calcankle(0.0, 0.0)[int(sg > 0)][0][2]
    T = T @ mat(Z * h)
    flange = cyl(Z * 11.0, Z, 10.0, 20.0)
    flange &= cub(-15.0, 15.0, -22.0, 22.0, 4.0, 18.0)
    n = flange + cyl(-Z * 9.0, Z, 30.0, 12.0)
    n = cut(n, Z * 0.0, Z, 6.05)
    # Flange flat directions relative to retaining screws require manufacturer drawing confirmation.
    holes0 = circ(16.0, 4, 45.0)
    for j, (x, y) in enumerate(holes0):
        n = cut(n, [x, y, 0.0], Z, 2.25)
        m.bolt(
            "G09" + tag + "_" + str(j),
            sl,
            T,
            [x, y, 16.0],
            Z,
            4,
            18,
            10.0,
            "G10" + tag,
            10.0,
        )
    stock(
        m,
        "G09" + tag,
        sl,
        n,
        "SFU01204-4 循環滾珠螺帽",
        113.0,
        "SFU01204",
        STEEL,
        "drive",
        "暫按 TBI 12×4，Ø24×40，外法蘭 Ø40×10 對邊30，PCD32。孔鐘位、油嘴與回珠管依交貨圖複核。",
        T,
    )
    q = cub(-16.0, 16.0, -17.5, 16.5, -6.0, 6.0, 2.9)
    q += cub(-16.8, 4.7, -27.9, -10.5, -13.0, 6.0, 3.3)
    q += cub(-16.8, -10.05, 9.8, 31.5, -6.0, 6.0, 1.50)
    q = cut(q, Z * 0, Z, 12.09)
    q = holes(q, [(x, y, 0) for x, y in GUIDES], Z, 2.54)
    for x, y in holes0:
        q = cut(q, [x, y, 1.0], Z, 2.0, 10.02)
    q = cut(q, [-14.5, 25.0, 0.0], X, 3.0, 10.0)
    if sg < 0:
        q = b.mirror(q, about=b.Plane.YZ)
    pmetal(
        m,
        "G10" + tag,
        sl,
        q,
        "踝滑座 " + tag,
        TEAL,
        note="中心 Ø24.18，4×M4深10，自上方鎖螺帽。M6 貫通球座，導孔 Ø5.08 試配後量滯滑。",
        mm=T,
    )


def sphere(m, key, owner, pt, sg, into, seat=7.10):
    r = 5.4
    L = 6.0
    d = sg * X
    start = pt - seat * d
    q = (
        cyl(-Z * (L / 2.0), Z, L, 3.0)
        + cyl(2.0 * Z, Z, 4.0, 3.05)
        + cyl(0.50 * Z, Z, 1.0, 4.3)
    )
    q += b.Pos(0, 0, seat) * b.Sphere(r)
    q = socket(q, 3.0, seat + r, 2.6)
    add_screw(
        m,
        key,
        mat(),
        owner,
        d,
        start,
        6,
        L,
        L,
        6.75,
        into,
        q,
        "踝球頭肩螺柱",
        "G12",
        style="SPH",
        note="球徑10.8，座面至球心7.10，端牙 M6 長6，專用旋壓捕球，需雙向拉脫驗證。",
    )


def linkleg(m, sg, tag):
    U0, P, N, J, TR = calcankle(0.0, 0.0)[int(sg > 0)]
    sphere(m, "G12" + tag + "T", "B" + tag, U0, sg, "G10" + tag)
    sphere(m, "G12" + tag + "A", "Ft", P, sg, "F35")
    g = organic(
        [
            ((0.0, 0.0), (0.0, 12.0), 6.85, 3.4),
            ((0.0, 12.0), (0.0, LINK - 12.0), 3.4, 3.4),
            ((0.0, LINK - 12.0), (0.0, LINK), 3.4, 6.85),
        ],
        3.0,
    )
    q = slab(g, xz(2.60), 5.20)
    for h in (0.0, LINK):
        q -= b.Pos(0, 0, h) * b.Sphere(5.455)
    pmetal(
        m,
        "G13" + tag,
        "D" + tag,
        q,
        "踝長推拉連桿",
        AL,
        "SCM",
        "孔距158，截面約6.8×5.2，兩端旋壓球座。須獨立驗證壓屈、擺角及拔脫力。",
        "車銑",
        TR,
        "G13",
    )


def shinplatforms(m):
    # All pads are transverse saddles, fixed to the ventral tibial bridge.
    h = cub(54.0, 140.0, -4.0, 49.0, 435.50, 441.50, 4.0)
    h = holes(h, [(97.0, 19.0, 439.0), (97.0, 40.0, 439.0)], Z, 3.0)
    t = cub(55.5, 139.0, -4.0, 45.0, 354.5, 363.5, 4.0)
    g = cub(68.0, 126.0, -2.0, 16.0, 227.5, 234.5, 4.5)
    for sg, tag in [(-1, "I"), (1, "O")]:
        R = anklemotor(sg)
        for i, (x, y) in enumerate(RS5back):
            p = at(R, [x, y, 50.5])
            h = cut(h, p, Z, 1.65)
            m.bolt(
                "G20" + tag + str(i + 1),
                "Sh",
                mat(),
                p,
                Z,
                3,
                14,
                6.0,
                "AN" + tag + "_M",
                10.0,
            )
        c = at(R, [0.0, 0.0, 0.0])
        h = cut(h, c, Z, 9.0)
        t = cut(t, c, Z, 6.25)
        for x, y in GUIDES:
            p = c + v(sg * x, y, 0.0)
            t = cut(t, v(p[0], p[1], 357.5), Z, 2.505, 6.02)
            g = cut(g, v(p[0], p[1], 232.0), Z, 2.505, 5.04)
    g += cub(77.5, 116.5, -4.0, 2.0, 227.5, 234.5, 1.0)
    for o, key, pp, z, d in [
        (h, "G20", (67.0, 97.0, 125.0), 438.5, 9.0),
        (t, "G21", (68.0, 97.0, 126.0), 359.0, 9.0),
        (g, "G22", (81.0, 97.0, 113.0), 231.0, 7.0),
    ]:
        r = holes(o, [(x, -4 + d * 0.5, z) for x in pp], Y, 1.5, d + 0.02)
        if key == "G20":
            h = r
        elif key == "G21":
            t = r
        else:
            g = r
    pmetal(
        m,
        "G20",
        "Sh",
        h,
        "脛骨上雙馬達承盤",
        BRONZE,
        note="Ø18 減重孔，兩束 4×M3 通過孔，厚 6",
    )
    pmetal(
        m,
        "G21",
        "Sh",
        t,
        "雙滾珠螺桿止推台",
        AL,
        note="Ø12.50 滑套孔。下止推座孔肩平行度待量，4× Ø5.01 導桿座。",
    )
    pmetal(
        m,
        "G22",
        "Sh",
        g,
        "脛骨下端限位與導向梁",
        TEAL,
        note="導桿盲孔深6，防撞行程需保留。",
    )


def legjacks(m):
    motorpack(m, "shin")
    shinplatforms(m)
    for sg, tag in [(-1, "I"), (1, "O")]:
        jack(m, sg, tag)
        linkleg(m, sg, tag)


STUDY = [
    ("G19", (77.0, 103.0), 491.0, 10.0),
    ("G20", (67.0, 97.0, 125.0), 438.5, 9.0),
    ("G21", (68.0, 97.0, 126.0), 359.0, 9.0),
    ("G22", (81.0, 97.0, 113.0), 231.0, 7.0),
    ("G25", (83.0, 108.0), 178.0, 10.0),
]


def upper_saddle(m):
    q = cub(70.0, 110.0, -18.5, 15.5, 501.0, 514.0, 3.2)
    q += cub(70.0, 110.0, -4.0, 15.5, 485.0, 502.0, 2.25)
    for x in (80.0, 100.0):
        for y in (-12.0, 8.0):
            z = 501.0 if y < 0 else 485.0
            p = v(x, y, z)
            q = cut(q, p, Z, 2.2)
            m.bolt(
                "G19_K" + str(int(x)) + "_" + str(int(y + 12)),
                "Sh",
                mat(),
                p,
                -Z,
                4.0,
                20 if y < 0 else 35,
                514 - z,
                "K26",
                12.0,
            )
    for x in (77.0, 103.0):
        q = cut(q, [x, 1.0, 491.0], Y, 1.5, 10.02)
    pmetal(m, "G19", "Sh", q, "膝下鞍座", AL, note="上四孔連接 K26，前端兩 M3 深10。")


def legbeam(m):
    p = [
        (83.0, 178.0),
        (81.0, 231.0),
        (71.0, 304.0),
        (68.0, 359.0),
        (67.0, 438.5),
        (77.0, 491.0),
    ]
    q = [
        (108.0, 178.0),
        (113.0, 231.0),
        (120.0, 304.0),
        (126.0, 359.0),
        (125.0, 438.5),
        (103.0, 491.0),
    ]
    lines = []
    for xs in [p, q]:
        lines += [(u, w, 5.2, 5.65) for u, w in zip(xs, xs[1:])]
    lines += [
        (p[0], q[0], 5.15),
        (p[-1], q[-1], 5.65),
        ((83.0, 178.0), (113.0, 231.0), 3.5),
        ((81.0, 231.0), (108.0, 178.0), 3.8),
    ]
    for i in [1, 3, 4]:
        lines.append((p[i], q[i], 4.65))
    lines += [
        ((97.0, 231.0), p[2], 4.0, 4.8),
        ((97.0, 231.0), q[2], 4.0, 4.8),
        (p[2], (97.0, 359.0), 4.8, 4.0),
        (q[2], (97.0, 359.0), 4.8, 4.0),
        ((97.0, 231.0), (97.0, 359.0), 4.45),
        ((97.0, 359.0), (97.0, 438.5), 4.2),
        ((97.0, 438.5), (77.0, 491.0), 4.0),
        ((97.0, 438.5), (103.0, 491.0), 4.0),
        ((68.0, 359.0), (97.0, 398.0), 4.0),
        ((126.0, 359.0), (97.0, 398.0), 4.0),
        ((97.0, 398.0), (67.0, 438.5), 4.0),
        ((97.0, 398.0), (125.0, 438.5), 4.0),
    ]
    g = organic(lines, 5.2)
    for k in list(g.interiors):
        if Polygon(k).area < 85:
            g = g.union(Polygon(k))
    hh = []
    for code, pp, z, d in STUDY:
        for j, x in enumerate(pp):
            hh.append((x, z, 1.65))
            m.bolt(
                "G23_" + code + "_" + str(j),
                "Sh",
                mat(),
                [x, -9.0, z],
                -Y,
                3,
                10 if d < 8 else 12,
                5,
                code,
                d,
                "LOW",
                "軸線垂直前板，對應橫梁攻牙",
            )
    for i, (lo, hi, depth) in enumerate(((234.8, 354.20, 22.0), (363.80, 435.2, 12.0))):
        a, b0 = lo + 7.0, hi - 7.0
        zlist = [a, 0.5 * (a + b0), b0]
        rib = cub(93.25, 100.75, -4.0, depth, lo, hi, 2.0, X)
        for j, z in enumerate(zlist):
            hh.append((97.0, z, 1.65))
            rib = cut(rib, [97.0, 1.0, z], Y, 1.50, 10.02)
            m.bolt(
                "G23_U" + str(i) + "_" + str(j),
                "Sh",
                mat(),
                [97.0, -9.0, z],
                -Y,
                3,
                12,
                5,
                "G24" + str(i),
                10.0,
                "LOW",
            )
        if i == 0:
            for z in (266.0, 325.0):
                rib -= cub(92.0, 102.0, 1.0, 17.0, z - 16.0, z + 16.0, 6.8, X)
        pmetal(
            m,
            "G24" + str(i),
            "Sh",
            rib,
            "脛骨立肋 " + str(i + 1),
            BRONZE,
            note="正交抗彎，配 3×M3 深10。",
        )
    sole(m, "G23", "Sh", xz(-4.0), g, 5.0, hh, "脛骨前弓分岔承力板", TEAL, matl="7075")


def yoke(m):
    T = mat(A)
    # Both primary bearing cups machined in a single fixture.
    q = cub(74.5, 116.0, -4.0, 33.0, 171.0, 185.0, 3.5)
    for x in (83.0, 108.0):
        q = cut(q, [x, 1.0, 178.0], Y, 1.5, 10.02)
    for sg, tag in [(-1, "I"), (1, "O")]:
        axis = sg * X
        g = organic(
            [
                ((25.0, 142.0), (14.0, 166.0), 10.30, 6.4),
                ((14.0, 166.0), (8.0, 177.0), 6.4, 6.5),
                ((25.0, 142.0), (25.0, 175.0), 9.5, 6.8),
            ],
            3.5,
        )
        q += slab(g, yz(92.0 + sg * 18.0 - 2.75), 5.5, [(25.0, 142.0, 7.005)])
        pmetal(
            m,
            "F31" + tag,
            "Sh",
            cyl(A + sg * 18.0 * X, X, 5.5, 7.0, 5.035),
            "踝俯仰軸套",
            BRONZE,
            "Cu",
            "壓入後量內徑10.07",
            "車削",
            code=None,
        )
        pmetal(
            m,
            "F32" + tag,
            "Ax",
            cyl(A + sg * 12.95 * X, X, 4.30, 7.3, 5.05),
            "萬向心軸向隔圈",
            DARK,
            "POM",
            "浮動間隙按實物調整",
            "車削",
        )
    for x in (83.0, 108.0):
        q = cut(q, [x, 1.0, 178.0], Y, 1.5, 10.02)
    pmetal(
        m,
        "G25",
        "Sh",
        q,
        "踝端雙臂叉座",
        TEAL,
        note="兩側 Ø14.01 連線同鏜，前側 M3 深10。",
    )
    cross = cub(-10.70, 10.70, -11.45, 11.45, -8.45, 8.45, 1.5, X)
    cross = cut(cross, [0.0, 0.0, 0.0], X, 5.01)
    for sg in (-1, 1):
        cross = cut(cross, [0.0, 8.65 * sg, 0.0], Y, 2.5, 5.62)
    pmetal(
        m,
        "F30",
        "Ax",
        cross,
        "踝雙軸萬向心",
        BRONZE,
        "SCM",
        "Ø10.02 主軸，M5 兩端深5.6，避免穿孔。",
        "車銑",
        T,
    )
    m.pin(
        "F33",
        "Ax",
        T,
        [0.0, 0.0, 0.0],
        X,
        10.0,
        42.0,
        0.0,
        4.0,
        9.0,
        (14.8, 1.2, 8.0),
        1,
    )
    for sg, tag in [(-1, "A"), (1, "P")]:
        pmetal(
            m,
            "F34" + tag,
            "Ft",
            cyl(A + sg * 13.95 * Y, Y, 4.50, 5.0, 3.53),
            "踝內外翻襯套",
            AL,
            "Cu",
            "Ø10 外，Ø7.06 內。",
            "車削",
        )
        q = (
            cyl(-2.50 * Z, Z, 5.00, 3.5)
            + cyl(-7.50 * Z, Z, 5.0, 2.5)
            + cyl(1.20 * Z, Z, 2.4, 4.7)
        )
        q = socket(q, 3.0, 2.40, 1.75)
        add_screw(
            m,
            "F36" + tag,
            mat(),
            "Ax",
            Y * sg,
            A + sg * 16.45 * Y,
            5.0,
            10.0,
            5.0,
            5.6,
            "F30",
            q,
            "踝內外翻肩銷",
            "F36",
            style="AX",
            note="Ø7×5.00，M5×5 端牙，頭部對邊3",
        )


def anklefork(m):
    # Moving fork about +Y after pitch about +X. Heel lugs share the nominal shoe envelope.
    q = cub(79.1, 113.4, 5.0, 48.0, 96.0, 109.0, 4.0)
    for sg in (-1, 1):
        g = organic(
            [
                ((92.0, 142.0), (92.0, 106.0), 7.65, 8.6),
                ((92.0, 109.0), (105.0, 104.0), 8.6, 6.0),
            ],
            3.0,
        )
        q += slab(g, xz(25.0 + sg * 13.95 + 2.25), 4.5, [(92.0, 142.0, 5.01)])
    x0 = A[0] + 4.9
    plane = A[1] + A_BACK
    for sg in (-1, 1):
        xl = x0 + sg * (A_R - 7.10)
        a, b0 = sorted([xl, xl - sg * 6.75])
        q += cub(a, b0, 38.25, plane + 5.9, 106.0, A[2] + A_Z + 5.60, 2.0, X)
        q = cut(q, [xl - sg * 5.50, plane, A[2] + A_Z], X, 3.0, 11.1)
        q = cut(q, [xl + sg * 4.0, plane, A[2] + A_Z], X, 5.1, 8.0)
    for x in (85.0, 106.0):
        for y in (12.0, 39.0):
            q = cut(q, [x, y, 101.0], Z, 2.0, 10.02)
    pmetal(
        m,
        "F35",
        "Ft",
        q,
        "踝下足弓叉與雙臂力耳",
        BRONZE,
        note="前後叉 Ø10.02，後方球頭橫攻 M6，底部四個 M4 深10。",
    )


def shinbody(m):
    upper_saddle(m)
    legbeam(m)
    yoke(m)
    anklefork(m)


def shin(m):
    legjacks(m)
    shinbody(m)
