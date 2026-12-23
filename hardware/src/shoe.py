# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Split sole, two crossbeams, fourth drive under the arch and a driven MTP rocker."""

import build123d as b
import numpy as np
from core import AL, BRONZE, DARK, TEAL, axes, cub, cut, cyl, organic, slab, yz
from drive import RS5back, RS5out, RS5pins, qdd
from geometry import X, Z, at, mat, rz, v
from kin import B03_TOE, HEEL, TOE, toe
from lower import TH, csseat, pmetal
from shapely.geometry import Point
from shapely.geometry import box as sbox
from shoulder import sole
from wrist_joint import add_screw, socket

# Intermediate B03 sole. revision.py installs the final P2 set.
BCL = B03_TOE[-1]


def toeDrive(m):
    a, b0, phi, rate, T = toe(0.0, B03_TOE)
    # Output clock set independently of the cable exit. The initial bolt positions leave the crank pin accessible.
    origin = HEEL
    t = TH @ mat(a=rz(phi + 30.0))
    qdd(m, "TM1", TH, 5, "Ft", "TM")
    # Rotor indexed relative to housing; uses the actual six output and three pin positions.
    md, ob = m.parts["TM1_O"]
    mm = t @ np.linalg.inv(TH)
    ob = axes(mm) * ob
    ob.label = "TM1_O"
    ob.color = b.Color(0.75, 0.48, 0.34)
    md["transform"] = t
    md["com"] = at(mm, md["com"])
    m.parts["TM1_O"] = (md, ob)
    crank = cyl([72.5, 3.0, 39.0], X, 9.0, 16.9)
    crank += cyl([72.50, b0[1], b0[2]], X, 9.0, 5.50)
    for u, w in RS5pins:
        crank = cut(crank, at(t, [u, w, 0.0]), X, 2.2, 7.4)
    for j, (u, w) in enumerate(RS5out):
        c = at(t, [u, w, -9.0])
        if np.linalg.norm(c[1:] - b0[1:]) < 9.0:
            continue
        crank = cut(crank, c, X, 2.14)
        crank = csseat(crank, c, -X, 4.0, 2.14)
        m.bolt(
            "M11_B" + str(j + 1), "TM", mat(), c, -X, 4.0, 12.0, 9.0, "TM1_O", 3.5, "CS"
        )
    crank = cut(crank, [71.0, b0[1], b0[2]], X, 2.0, 6.02)
    crank = cut(crank, HEEL, X, 3.68)
    pmetal(
        m,
        "M11",
        "TM",
        crank,
        "趾驅短曲柄",
        BRONZE,
        note="13 mm 曲柄。孔相位依中立四桿解，先對三銷再鎖入。肩銷 M4 深6。",
    )
    # The link is a plain bearing yoke. Its zero frame follows the actual 96 mm centre line.
    g = organic(
        [
            ((0.0, 0.0), (12.0, 0.0), 5.5, 3.10),
            ((12.0, 0.0), (BCL - 12.0, 0.0), 3.1),
            ((BCL - 12.0, 0.0), (BCL, 0.0), 3.1, 5.50),
        ],
        3.0,
    )
    sole(
        m,
        "M12",
        "TL",
        T @ yz(-2.0),
        g,
        4.0,
        [(0, 0, 2.54), (BCL, 0, 2.54)],
        "足弓傳力桿",
        AL,
        matl="7075",
    )
    for tag, yz1, owner, x, tgt in [
        ("H", b0, "TM", 68.0, "M11"),
        ("F", a, "Toe", 69.0, "M16"),
    ]:
        length = x - 62.85
        stud = (
            cyl(-Z * length * 0.5, Z, length, 2.5)
            + cyl(-Z * (length + 2.5), Z, 5.0, 2.0)
            + cyl(Z * 1.5, Z, 3.0, 4.15)
        )
        stud = socket(stud, 2.5, 3.0, 1.9)
        add_screw(
            m,
            "M13" + tag,
            mat(),
            owner,
            -X,
            v(62.85, *yz1[1:]),
            4.0,
            length + 5.0,
            5.0,
            6.0,
            tgt,
            stud,
            "趾連桿肩銷",
            "M13" + tag,
            note="Ø5 肩長 %.2f，端牙 M4 長5。離合間隙用墊圈實配。" % length,
        )
        pmetal(
            m,
            "M14" + tag,
            owner,
            cyl(v((x + 67.1) * 0.5, *yz1[1:]), X, x - 67.1, 4.0, 2.55),
            "連桿側墊片",
            DARK,
            "POM",
            proc="車削",
        )


def rocker(m):
    u = toe(0.0, B03_TOE)[0]
    q = cub(57.0, 133.0, -154.5, -114.0, 5.5, 12.0, 12.0)
    # Reinforced rear pad under the MTP axis. The outer sweep clears the proximal fork.
    q += cub(59.0, 131.0, -127.0, -91.75, 5.50, 10.50, 5.4)
    for tag, sg in [("I", -1), ("O", 1)]:
        x = 95.0 + 23.0 * sg
        g = [
            ((-119.0, 10.0), (-93.0, 24.50), 5.95, 8.0),
            ((-131.0, 10.0), (-101.0, 17.0), 4.0, 5.0),
        ]
        if sg < 0:
            g += [((-93.0, 24.5), tuple(u[1:]), 7.95, 5.6)]
        g = organic(g, 3.0).intersection(sbox(-135.0, 6.0, -84.0, 62.0))
        q += slab(g, yz(x - 3.0), 6.0, [(-93.0, 24.5, 5.01)])
        pmetal(
            m,
            "M17" + tag,
            "Toe",
            cyl([x, -93.0, 24.5], X, 6.0, 5.0, 4.025),
            "前掌轉軸襯套",
            BRONZE,
            "Cu",
            "10×8.05×6，壓入後再驗轉矩。",
            "車削",
        )
        pmetal(
            m,
            "M18" + tag,
            "Ft",
            cyl([95.0 + sg * 19.05, -93.0, 24.5], X, 1.7, 5.5, 4.04),
            "趾側分隔環",
            DARK,
            "POM",
            proc="車削",
        )
    q = cut(q, [72.0, u[1], u[2]], X, 2.0, 6.2)
    for k in range(3):
        q -= cub(77.0 + k * 13.0, 87.0 + k * 13.0, -149.0, -120.0, 4.0, 13.0, 4.8)
    pmetal(
        m,
        "M16",
        "Toe",
        q,
        "蹠趾搖臂與前腳掌",
        TEAL,
        note="趾軸到推點半徑19，兩個 Ø10.02 套孔。M4 連桿肩銷通牙。左右各一整片前掌。",
    )
    m.pin("M19", "Ft", mat(), TOE, X, 8.0, 52.4, 0.0, 3.0, 8.0, (12.0, 1.0, 6.0), 1)
    pmetal(
        m,
        "M20",
        "Toe",
        cub(55.5, 134.5, -157.0, -91.25, 0.0, 5.50, 10.0),
        "前掌止滑墊",
        DARK,
        "PU",
        "厚 5.5。底面 Z=0，貼合後實測平整度。",
        "裁切貼合",
    )


def arch(m):
    # Upper support across the left/right medial arches.
    q = cub(75.0, 121.50, -2.0, 52.0, 86.0, 96.0, 4.0)
    q -= cub(90.0, 101.0, 1.0, 48.0, 85.0, 97.0, 4.8)
    for i, x in enumerate((85.0, 106.0)):
        for j, y in enumerate((12.0, 39.0)):
            p = v(x, y, 86.0)
            q = cut(q, p, Z, 2.22)
            m.bolt(
                "M21_" + str(i) + str(j),
                "Ft",
                mat(),
                p,
                -Z,
                4.0,
                18.0,
                10.0,
                "F35",
                10.0,
            )
    for x in (75.0, 121.5):
        for y in (5.0, 46.0):
            q = cut(q, [x + (5.5 if x == 75 else -5.5), y, 91.0], X, 2.0, 11.02)
    pmetal(m, "M21", "Ft", q, "踝下橫橋", AL, note="邊孔 M4×11，底面四孔上鎖至 F35。")
    for x, sg, tag in [(75.0, -1, "I"), (121.50, 1, "O")]:
        g = organic(
            [
                ((-66.0, 10.0), (-19.0, 57.0), 6.0, 6.5),
                ((-19.0, 57.0), (5.0, 91.0), 5.0, 6.5),
                ((5.0, 91.0), (46.0, 91.0), 6.4),
                ((46.0, 91.0), (51.0, 10.0), 5.8, 7.5),
                ((51.0, 10.0), (23.0, 61.0), 7.0, 4.8),
                ((23.0, 61.0), (5.0, 91.0), 4.8),
                ((-13.0, 55.0), (43.0, 75.0), 5.0),
                ((-66.0, 10.0), (-41.0, 10.0), 6.0),
            ],
            3.5,
        )
        if sg > 0:
            r = Point(3.0, 39.0).buffer(24.7, quad_segs=48)
            g = (
                g.union(r)
                .union(
                    organic(
                        [
                            ((-41.0, 10.0), (-8.0, 18.0), 6.0, 5.8),
                            ((40.0, 22.0), (20.0, 29.0), 5.0, 7.0),
                        ],
                        2.0,
                    )
                )
                .buffer(1.8)
                .buffer(-1.8)
            )
        else:
            g = g.difference(Point(3.0, 39.0).buffer(21.0, quad_segs=48))
        g = g.intersection(sbox(-75.0, 5.5, 61.0, 96.0)).simplify(0.045)
        h = [
            (y, z, 2.20)
            for z, y1 in [(91.0, (5.0, 46.0)), (10.0, (-66.0, -41.0, 51.0))]
            for y in y1
        ]
        if sg > 0:
            h += [(3.0 + y, 39.0 + z, 1.65) for y, z in RS5back] + [(3.0, 39.0, 12.0)]
        th = 6.0 if sg > 0 else 5.0
        sole(
            m,
            "M22" + tag,
            "Ft",
            yz(x if sg > 0 else x - th),
            g,
            th,
            h,
            "足弓側梁 " + tag,
            TEAL if sg > 0 else AL,
            matl="7075",
        )
        for j, (y, z, r) in enumerate(h[:5]):
            m.bolt(
                "M22" + tag + str(j),
                "Ft",
                mat(),
                [x + sg * th, y, z],
                X * sg,
                4.0,
                14.0,
                th,
                "M21" if j < 2 else "M23",
                11.0,
                "LOW",
            )
        if sg > 0:
            for j, (y, z, r) in enumerate(h[5:9]):
                m.bolt(
                    "M22_M" + str(j),
                    "Ft",
                    mat(),
                    [127.5, y, z],
                    X,
                    3.0,
                    14.0,
                    6.0,
                    "TM1_M",
                    10.0,
                )
    base = cub(75.0, 121.5, -77.0, 67.0, 5.50, 14.50, 4.6)
    for x in (75.0, 121.5):
        for y in (-66.0, -41.0, 51.0):
            base = cut(base, [x + (5.5 if x == 75 else -5.5), y, 10.0], X, 2.0, 11.02)
    for j in range(3):
        base -= cub(88.0, 109.0, -68.0 + 41.0 * j, -35.0 + 41.0 * j, 4.5, 15.5, 8.0)
    for x in (80.0, 110.0):
        g = organic(
            [
                ((-93.0, 24.5), (-63.0, 10.0), 8.0, 5.15),
                ((-93.0, 24.5), (-80.0, 11.0), 7.8, 5.5),
            ],
            3.0,
        )
        g = g.intersection(sbox(-102.0, 5.6, -54.0, 42.0))
        base += slab(g, yz(x - 3.0), 6.0, [(-93.0, 24.5, 4.01)])
    for x in (75.0, 121.5):
        for y in (-66.0, -41.0, 51.0):
            base = cut(base, [x + (5.5 if x == 75 else -5.5), y, 10.0], X, 2.0, 11.02)
    pmetal(
        m,
        "M23",
        "Ft",
        base,
        "足底橋與前掌叉",
        AL,
        note="側邊 M4 深11，足尖鉸軸孔 Ø8.02。",
    )
    for name, y0, y1, w in [("H", 17.0, 75.0, 37.0), ("B", -81.0, -36.0, 42.0)]:
        pmetal(
            m,
            "M24" + name,
            "Ft",
            cub(95.0 - w, 95.0 + w, y0, y1, 0.0, 5.50, 11.0),
            "腳跟止滑墊" if name == "H" else "蹠下止滑墊",
            DARK,
            "PU",
            "厚 5.50，與趾墊同一地面。自由邊須有襯底。",
            "裁切貼合",
        )


def shoe(m):
    toeDrive(m)
    rocker(m)
    arch(m)
