# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""B03 lower limb. Coordinates in mm, neutral assembly. Left design first.
Mirror registration in rig.py preserves fastener names; no OEM STEP model is redistributed."""

import build123d as b
import numpy as np
from core import (
    AL,
    BRONZE,
    DARK,
    GUN,
    TEAL,
    circ,
    cub,
    cut,
    cyl,
    loc,
    organic,
    slab,
    yz,
)
from drive import (
    RS0back,
    RS0out,
    RS3back,
    RS3out,
    qdd,
)
from geometry import X, Y, Z, at, mat, rz, v
from kin import BELTX, HEEL, KDRV, RA, RB, SCREW_X, SCREW_Y, SEP, K, V
from kin import R as ROLL
from shapely.geometry import Point
from shapely.ops import unary_union

TROLL = mat(ROLL, np.column_stack((X, -Z, Y)))
TYAW = mat(V)
TK = mat(KDRV, np.column_stack((Y, Z, X)))
TH = mat(HEEL, np.column_stack((Y, Z, X)))


def pmetal(
    m,
    key,
    owner,
    o,
    name,
    col=AL,
    material="7075",
    note="",
    proc="CNC",
    mm=None,
    code=None,
):
    m.add(
        key,
        owner,
        mat() if mm is None else mm,
        o,
        name,
        material,
        col,
        process=proc,
        notes=note,
        code=key if code is None else code,
    )


def stock(m, key, owner, o, name, gram, sku, col=DARK, role="part", note="", mm=None):
    m.add(
        key,
        owner,
        mat() if mm is None else mm,
        o,
        name,
        "BUY",
        col,
        gram,
        sku,
        "組內" if sku.endswith("_SUB") else "外購",
        note,
        role,
    )


def motorpack(m, axis="all"):
    if axis in ("all", "thigh"):
        qdd(m, "HRL", TROLL, 0, "HL", "Ab")
        qdd(m, "HYL", TYAW, 0, "Ab", "Th")
        qdd(m, "KML", TK, 3, "Th", "KP")
        m.parts["KML_M"][0]["gram"] += 20.0
    if axis in ("all", "shin"):
        for sg, tag in [(-1, "I"), (1, "O")]:
            f = anklemotor(sg)
            qdd(m, "AN" + tag, f, 5, "Sh", "S" + tag)
    if axis in ("all", "foot"):
        qdd(m, "TM1", TH, 5, "Ft", "TM")


def anklemotor(sg):
    return mat([SCREW_X + SEP * sg, SCREW_Y, 391.0], rz(90.0 - sg * 21.5))


def swingarm(m):
    # Shares the three clear holes of the original PL_03 (outer face X141).
    sh = cub(127.1, 133.0, -11.0, 29.0, 809.0, 871.0, 4.8, X)
    sh += cub(127.1, 133.0, 19.0, 35.0, 786.5, 829.0, 2.8, X)
    sh += cub(105.0, 131.0, 27.0, 34.0, 786.5, 820.8, 4.0, Y)
    sh += cub(72.5, 112.0, 27.0, 34.0, 785.0, 823.0, 4.0, Y)
    # Trim the high middle of the arch, and relieve the factory rear.
    sh -= cub(126.0, 134.0, -12.0, 14.0, 808.0, 833.0, 4.0, X)
    sh -= cub(126.0, 134.0, -5.0, 23.0, 838.0, 854.0, 6.0, X)
    sh = cut(sh, [91.0, 30.0, 804.0], Y, 8.5)
    for j, y in enumerate([-6.0, 9.0, 24.0]):
        sh = cut(sh, [130.0, y, 865.0], X, 2.5)
        stock(
            m,
            "F01_W" + str(j + 1),
            "HL",
            cyl([141.5, y, 865.0], X, 1.0, 4.5, 2.65),
            "薄墊片",
            0.33,
            "D5x1",
            AL,
            "fastener",
        )
        m.bolt(
            "F01_H" + str(j + 1),
            "HL",
            mat(),
            [142.0, y, 865.0],
            X,
            5,
            14,
            9,
            "PL_03_SADDLE",
            5.90,
            "SH",
            "M5×14 配1厚墊片，原接口 3 孔",
        )
    for i, (x, y) in enumerate(RS0back):
        pt = at(TROLL, [x, y, 59.0])
        sh = cut(sh, pt, Y, 1.67, 28.0)
        m.bolt(
            "F01_R" + str(i + 1),
            "HL",
            mat(),
            pt,
            Y,
            3,
            10,
            7.0,
            "HRL_M",
            4.0,
            "SH",
            "後端鎖入 3 mm",
        )
    pmetal(
        m,
        "PL_03_SADDLE",
        "HL",
        sh,
        "外髖繞行鞍座",
        TEAL,
        note="原三孔保留。M5 端面齊平，實測螺紋，背面 4 孔對 RS00 殼體。",
    )
    # Orthogonal output wrist below the hip. Edge relief gives access to the upright rear bolts.
    bracket = cub(71.0, 111.0, -35.0, -25.0, 770.0, 823.0, 5.0, Y)
    bracket += cub(66.0, 110.0, -35.0, 16.0, 764.0, 770.1, 5.0, Z)
    bracket = cut(bracket, [91, -30, 804], Y, 6.0)
    bracket = cut(bracket, [87, -4, 767], Z, 7.0)
    for i, (x, y) in enumerate(RS0out):
        pt = at(TROLL, [x, y, -10.0])
        bracket = cut(bracket, pt, Y, 1.65, 23.0)
        m.bolt("F02_O" + str(i + 1), "Ab", mat(), pt, -Y, 3, 14, 10.0, "HRL_O", 5.0)
    for i, (x, y) in enumerate(RS0back):
        pt = at(TYAW, [x, y, 58.1])
        bracket = cut(bracket, pt, Z, 1.65, 16.0)
        m.bolt("F02_Y" + str(i + 1), "Ab", mat(), pt, Z, 3, 9, 6.1, "HYL_M", 4.0)
    pmetal(
        m,
        "F02",
        "Ab",
        bracket,
        "股骨上端正交轉接叉",
        BRONZE,
        note="兩軸面直角。下板上面朝髖側，為十字轉接座。",
    )
    foot = cub(69.6, 106.5, -29.0, 20.0, 700.0, 712.0, 3.0)
    foot = cut(foot, [87, -4, 706], Z, 5.5)
    for i, (x, y) in enumerate(RS0out):
        pt = at(TYAW, [x, y, -12.0])
        foot = cut(foot, pt, Z, 1.65, 26.0)
        m.bolt("F03_Y" + str(i + 1), "Th", mat(), pt, -Z, 3, 16, 12.0, "HYL_O", 5.0)
    for y in (-23.0, 14.0):
        foot = cut(foot, [75.1, y, 705.0], X, 2.0, 11.02)
    pmetal(
        m, "F03", "Th", foot, "大腿旋轉下座", BRONZE, note="接膝橋側面，M4 兩孔深 11。"
    )


def kbear(m, tag, x, sign):
    for j, (ro, ri, h, wt, own, c) in enumerate(
        [
            (14.0, 12.12, 8.0, 9.1, "Th", AL),
            (8.36, 6.0, 8.0, 5.5, "Sh", BRONZE),
            (12.09, 8.39, 7.95, 4.4, "Sh", GUN),
        ]
    ):
        stock(
            m,
            "K02" + tag + str(j),
            own,
            cyl([x, -2.0, 547.0], X, h, ro, ri),
            "6001 ZZ " + ["外圈", "內圈", "鋼珠與蓋預留"][j],
            wt,
            "6001ZZ" + ("_SUB" if j else ""),
            c,
            "bearing",
            "12×28×8，按外形分圈，內部與密封肩部為假設，軸向支承面待比對。",
        )


def kneeframe(m):
    # Full RS03 rear cover has a smaller diameter than the output disc.
    y, z = KDRV[1:]
    plate = Point(y, z).buffer(53.8, quad_segs=68)
    a = (y - 13.0, 705.0)
    b0 = (y + 23.0, 705.0)
    g = organic(
        [
            (a, b0, 5.7),
            (a, (y - 28.0, z + 39.0), 5.7, 7.0),
            (b0, (y + 25.0, z + 41.0), 5.7, 8.0),
            ((y - 25.0, z - 40.0), (-28.0, 577.0), 9.0, 7.5),
            ((y + 24.0, z - 39.0), (6.0, 572.0), 9.0, 7.0),
            ((-28.0, 577.0), (-2.0, 547.0), 7.5, 18.0),
            ((6.0, 572.0), (-2.0, 547.0), 7.0, 17.5),
            ((-28.0, 577.0), (-8.0, 577.0), 7.5),
            ((-8.0, 577.0), (-2.0, 547.0), 6.0, 17.0),
        ],
        3.0,
    )
    p = plate.union(g).buffer(1.35).buffer(-1.35).simplify(0.058)
    q = slab(p, yz(63.6), 6.0)
    q += cub(68.0, 73.6, -35.5, 13.0, 571.0, 585.0, 3.0, X)
    q += cyl([70.6, -2, 547], X, 6, 18.0)
    # Raised transverse cheek reaches the bearing register and crosshead.
    g2 = organic(
        [
            ((-28.0, 577.0), (-2.0, 547.0), 7.4, 18.0),
            ((5.0, 578.0), (-2.0, 547.0), 7.0, 18.0),
            ((-28.0, 577.0), (5.0, 578.0), 7.0),
        ],
        2.5,
    )
    q += slab(g2, yz(68.0), 5.6)
    q = cut(q, [65.0, y, z], X, 36.75)
    for j, (u, w) in enumerate(RS3back):
        pt = at(TK, [u, w, -3.5])
        q = cut(q, pt, X, 2.18, 18.0)
        m.bolt("K11_M" + str(j + 1), "Th", mat(), pt, -X, 4, 12, 6.0, "KML_M", 8.0)
    for j, y1 in enumerate((-23.0, 14.0)):
        pt = [63.6, y1, 705.0]
        q = cut(q, pt, X, 2.15, 15.0)
        m.bolt("K11_H" + str(j + 1), "Th", mat(), pt, -X, 4, 16, 6.0, "F03", 11.0)
    out = slab(g2, yz(108.4), 10.0)
    span = cub(73.6, 108.40, -35.0, -3.0, 571.0, 585.0, 2.8, X)
    for tag, sg, x, sh in [("I", -1, 63.6, q), ("O", 1, 118.4, out)]:
        sh = cut(sh, [x, -2, 547], X, 11.74)
        sh = cut(sh, [x - sg * 3.99, -2, 547], X, 14.0, 8.02)
        for j, py in enumerate((-28.0, -10.0)):
            p = v(x, py, 578.0)
            sh = cut(sh, p, X, 2.7)
            if sg < 0:
                sh = csseat(sh, p, -X, 5.0, 2.70)
            span = cut(span, p - sg * 16.5 * X, X, 2.5, 13.02)
            m.bolt(
                "K1" + tag + "_" + str(j + 1),
                "Th",
                mat(),
                p,
                sg * X,
                5,
                20,
                10.0,
                "K13",
                13.0,
                "CS" if sg < 0 else "SH",
                "穿 10，鎖入 10，橫樑兩端獨立",
            )
        kbear(m, tag, x - sg * 4.0, sg)
        pmetal(
            m,
            "K11" if sg == -1 else "K12",
            "Th",
            sh,
            "膝內側承座與驅動環" if sg == -1 else "膝外側承座",
            TEAL,
            note="Ø28 ×8 軸承臺階，留 Ø23.48 止口，兩側同軸合鏜。",
        )
    pmetal(m, "K13", "Th", span, "膝上抗扭橫梁", AL, note="端面各 2×M5，孔深13。")


def belt(m):
    # HTD 5M effective pitch. Tooth sweep is bounded, individual conjugate tooth geometry is not manufactured from this model.
    center = K[1:]
    axis = KDRV[1:]

    # External common tangents, concentric smooth pitch-volume approximation.
    def profile(dr):
        return unary_union(
            [
                Point(*p).buffer(r + dr, quad_segs=112)
                for p, r in ((center, RB), (axis, RA))
            ]
        ).convex_hull

    b = profile(1.65).difference(profile(-0.50))
    stock(
        m,
        "K20",
        "Th",
        slab(b, yz(BELTX - 7.5), 15.0),
        "360-5M-15 齒形帶包絡",
        24.0,
        "HTD360",
        DARK,
        "belt",
        "72 齒。節線長360，寬15，齒合以光滑包絡取代。額定張力及張緊工法須原廠驗證。",
    )
    w = KDRV[1:]
    pt = np.r_[BELTX, w]
    q = cyl(pt, X, 16.0, RA - 0.60)
    q += cyl(np.r_[63.05, w], X, 8.1, 18.8)
    for sx in (42.45, 59.55):
        q += cyl(np.r_[sx, w], X, 1.10, RA + 1.7)
    q = cut(q, pt, X, 5.0)
    for j, (u, v0) in enumerate(RS3out):
        pos = at(TK, [u, v0, -20.0])
        q = cut(q, pos, X, 2.2)
        q = cut(q, pos - 2.85 * X, X, 3.66, 5.70)
        m.bolt("K21_D" + str(j + 1), "KP", mat(), pos, -X, 4, 25, 20.0, "KML_O", 6.0)
    pmetal(
        m,
        "K21",
        "KP",
        q,
        "膝驅動 28T 皮帶輪",
        BRONZE,
        note="HTD 5M×15，28T，節圓44.563。模型為節線包絡。兩導邊，自軸座面量頭下20，6×M4。",
    )
    # Output drum and captured axle, torque via axial 3 mm parallel key into polymer-free saddle.
    q = cyl([52.0, -2.0, 547.0], X, 18.0, RB - 0.60) + cyl(
        [62.30, -2.0, 547.0], X, 2.60, 8.0
    )
    q += cyl([91.10, -2.0, 547.0], X, 55.0, 6.0)
    q = cut(q, [112.10, -2.0, 547.0], X, 2.5, 13.02)
    q -= cub(75.0, 105.0, 2.20, 5.0, 545.50, 548.50)
    # Lightening pockets; end web left intact.
    for x, y in circ(19.8, 7, 12.0):
        q = cut(q, [51.0, -2.0 + x, 547.0 + y], X, 6.1, 23.0)
    pmetal(
        m,
        "K22",
        "Sh",
        q,
        "膝 40T 從輪及承軸",
        AL,
        "SCM",
        "HTD 5M×15，40T 節圓 63.662。Ø12×55 軸頸，3×3平鍵槽。外端 M5 深13，輪廓需依帶廠加工。",
        "車銑",
    )
    stock(
        m,
        "K23",
        "Sh",
        cub(75.0, 105.0, 2.2, 5.2, 545.5, 548.5),
        "3×3×30 平鍵",
        2.12,
        "KEY3",
        BRONZE,
    )
    for i, (a, b0) in enumerate(((71.6, 74.6), (105.4, 110.4))):
        pmetal(
            m,
            "K24" + str(i),
            "Sh",
            cyl([(a + b0) * 0.5, -2.0, 547.0], X, b0 - a, 8.0, 6.04),
            "膝軸內圈隔套",
            AL,
            "SCM",
            proc="車削",
        )
    pmetal(
        m,
        "K25",
        "Sh",
        cyl([119.75, -2.0, 547.0], X, 2.3, 8.0, 2.7),
        "膝軸防退端蓋",
        BRONZE,
        "SCM",
        proc="車削",
    )
    m.bolt("K25_B", "Sh", mat(), [120.9, -2.0, 547.0], X, 5, 12, 2.3, "K22", 13.0)
    sh = cyl([90.0, -2.0, 547.0], X, 30.8, 14.2) + cub(
        74.6, 105.4, -17.5, 13.5, 514.0, 547.0, 3.0, Z
    )
    sh = cut(sh, [90.0, -2.0, 547.0], X, 6.02)
    sh -= cub(72.0, 108.0, 2.0, 5.5, 545.48, 548.52)
    for x in (80.0, 100.0):
        for y in (-12.0, 8.0):
            sh = cut(sh, [x, y, 520.0], Z, 2.0, 12.02)
    pmetal(
        m,
        "K26",
        "Sh",
        sh,
        "脛骨頂鞍座",
        TEAL,
        note="3 mm 平鍵穿通，Ø12.04 軸孔。下方 4×M4 深12，依軸線同鏜。",
    )


def thigh(m):
    motorpack(m, "thigh")
    swingarm(m)
    kneeframe(m)
    belt(m)


def csseat(sh, p, d, od, r):
    height = {3.0: 3.0, 4.0: 3.75, 5.0: 4.5}[od] - r
    return sh - loc(np.asarray(p) - d * (height - 0.3) / 2, d) * b.Cone(
        r, r + height + 0.30, height + 0.3
    )


def remove(m, ids):
    m.screws = [q for q in m.screws if q["id"] not in ids]
    for k in ids:
        md, _ = m.parts.pop(k)
        m.groups[md["owner"]].remove(k)
        if not any(row[0]["code"] == md["code"] for row in m.parts.values()):
            m.catalog.pop(md["code"], None)
            m.plates.pop(md["code"], None)


def adaptpelvis(m):
    remove(
        m,
        [
            k
            for k in m.parts
            if k.startswith("P09") or k.startswith(("PL_01D", "PR_01D"))
        ],
    )
    for side in "LR":
        pref = "P" + side + "_01"
        bolts = [q for q in m.screws if q["id"].startswith(pref + "B")]
        md, obj = m.parts[pref]
        mm = md["transform"]
        plate = m.catalog[pref][1]
        flat = m.plates[pref]
        remove(m, [q["id"] for q in bolts] + [pref])
        for bolt in bolts:
            c = at(np.linalg.inv(mm), bolt["seat"])
            plate = csseat(plate, c, Z, 4.0, 2.20)
            m.bolt(
                bolt["id"],
                "PI",
                mm,
                c,
                Z,
                4.0,
                14.0,
                7.0,
                "P" + side + "_M",
                8.0,
                "CS",
                "沉頭與外側齊平。換新髖板並量轉動間隙。",
            )
        m.add(
            pref,
            "PI",
            mm,
            plate,
            "髖外板 " + side + " 齊平版",
            "6061",
            TEAL,
            code="P_" + side + "7",
            process="板件 CNC",
            notes="保持原孔中心，外側 8×M4 90°沉頭。移除台架 P09，保留兩處底孔，不得保留向外凸螺頭。",
            section=flat,
        )
