# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""L3 uses Pololu 4847, a custom steel m0.8 15/55 stage and Tr8×1.5.
All lengths in mm. Z points up the arm. No thread helices in the simplified joint model."""

import math
from functools import lru_cache

import build123d as b
import numpy as np
from core import (
    AL,
    BRONZE,
    COPPER,
    DARK,
    GUN,
    STEEL,
    TEAL,
    circ,
    cub,
    cut,
    cyl,
    holes,
    organic,
    slab,
    yz,
)
from geometry import DEG, WU, X, Z, at, mat, rodmat, rz, v
from lift_params import ALPHA, MOD, RODL, SHIFT, YMOT, YSC, ZB, ZN, law

MOUNT = 54.0  # hole-pair line to +X, positive toward +Y in the U frame


def involute_shape(n):
    rp = MOD * n / 2
    rb = rp * math.cos(ALPHA)
    sh = SHIFT if n == ZN else -SHIFT
    ra = rp + (1 + sh) * MOD
    rf = rp - (1.25 - sh) * MOD
    inv = lambda a: math.tan(a) - a

    def half(rad):
        return (
            (math.pi / 2 + 2 * sh * math.tan(ALPHA)) / n
            + inv(ALPHA)
            - inv(math.acos(min(1, rb / rad)))
            - 0.018 / (2 * rp)
        )

    def p(r, t):
        return (float(r * math.cos(t)), float(r * math.sin(t)), 0.0)

    rs = max(rb, rf)
    angles = [0.0 if rf < rb else math.acos(rb / rf), math.acos(rb / ra)]
    rad = rb / np.cos(np.linspace(*angles, 11))
    pitch = math.tau / n
    E = []
    for k in range(n):
        t = k * pitch
        if rs > rf + 1.0e-5:
            E.append(b.Edge.make_line(p(rf, t - half(rs)), p(rs, t - half(rs))))
        E.append(b.Edge.make_spline([p(r, t - half(r)) for r in rad]))
        E.append(
            b.Edge.make_circle(
                ra, start_angle=(t - half(ra)) / DEG, end_angle=(t + half(ra)) / DEG
            )
        )
        E.append(b.Edge.make_spline([p(r, t + half(r)) for r in rad[::-1]]))
        if rs > rf + 1.0e-5:
            E.append(b.Edge.make_line(p(rs, t + half(rs)), p(rf, t + half(rs))))
        E.append(
            b.Edge.make_circle(
                rf,
                start_angle=(t + half(rs)) / DEG,
                end_angle=(t + pitch - half(rs)) / DEG,
            )
        )
    result = b.Face(b.Wire(E))
    assert result.is_valid
    return result


@lru_cache(None)
def blank(n):
    face = involute_shape(n)
    ang = 90.0 if n == ZN else -90 + 180.0 / n
    return b.Rot(0, 0, ang) * b.extrude(face, amount=8.0, dir=(0, 0, 1))


def dshape(radius, x, lo, hi):
    return cyl(Z * (lo + hi) / 2, Z, hi - lo, radius) - cub(
        x, radius + 2, -radius - 1, radius + 1, lo - 1.0, hi + 1.0
    )


def screwgear():
    q = blank(ZB) + cyl(Z * (-1.27), Z, 2.7, 5.6)
    q -= dshape(3.025, 2.36, -3.7, 8.25)
    q = holes(q, [(x, y, 4.0) for x, y in circ(12.5, 6, 30)], Z, 4.5)
    return q


def drivegear():
    q = (
        blank(ZN)
        + cyl(Z * 9.175, Z, 2.55, 4.0)
        + cyl(Z * 10.595, Z, 0.41, 2.95)
        + cyl(Z * 13.1, Z, 5, 2.5)
    )
    q -= dshape(2.025, 1.54, -1.0, 8.43)
    # Stock D-flat begins 4.5 mm from the gearmotor datum, 0.28 mm inside the pinion.
    q = cut(q, [0.0, 0.0, 0.40], Z, 2.05, 1.00)
    return q


def thbearing(m, tag, z, side):
    # rotation always travels with the 6 mm shaft side. Stations are the washer faces.
    for i, (zz, ro, ri, t, owner, shade, w) in enumerate(
        [
            (0.7, 6.90, 3.0, 1.40, "Power", BRONZE, 1.1),
            (2.50, 6.6, 3.45, 2.16, "Power", GUN, 1.4),
            (4.30, 7.0, 3.125, 1.40, "U", STEEL, 1.2),
        ]
    ):
        p = v(0, YSC, z + zz if side > 0 else z + 5 - zz)
        m.add(
            tag + "_" + str(i),
            owner,
            WU,
            cyl(p, Z, t, ro, ri),
            "F6-14M 止推軸承 " + ["軸圈", "球列占位", "座圈"][i],
            "BUY",
            shade,
            w,
            "F6-14M" if i == 0 else "F6-14M_SUB",
            "外購" if i == 0 else "組內",
            "6×14×5，需確認座肩與承載方向，球列與環厚為分件假設",
            "bearing",
        )


def reducer(m):
    mz = 119.4
    m0 = WU @ mat([0, YMOT, mz])
    case = (
        cyl(Z * (-11.5), Z, 23, 12.5)
        + cyl(Z * (-38.4), Z, 30.8, 12.20)
        + cyl(Z * (-61.4), Z, 15.2, 12.5)
    )
    case += cyl(Z * 1.25, Z, 2.5, 3.5)
    case = cut(case, Z * 0, Z, 2.055, 6)
    patt = [rz(MOUNT) @ v(x, 0, 0) for x in (-8.5, 8.5)]
    case = holes(case, [p - 3 * Z for p in patt], Z, 1.5, 6.02)
    m.add(
        "J4_M",
        "U",
        m0,
        case,
        "Pololu 4847 高功率 12V／48 CPR",
        "BUY",
        DARK,
        102.70,
        "P4847",
        "外購",
        "99:1 型，外徑 25，編碼器 69，縱向安裝；尾線另走側窗",
        "drive",
    )
    m.add(
        "J4_O",
        "Pinion",
        m0,
        cyl(Z * 3.50, Z, 2.0, 2.0) + dshape(2.0, 1.50, 4.50, 12.5),
        "電機 D 軸 4 mm",
        "BUY",
        STEEL,
        1.0,
        "P4847_SUB",
        "組內",
        "端部平面長度及相位須量實物",
        "drive",
    )
    # Six OEM leads project along the cap, 4 deg relative to the housing datum.
    f = m0 @ mat(-58.15 * Z, rz(MOUNT + 4.0))
    # Flattened jacket blends from the six lead exits to the round bundle.
    p0 = b.Plane(origin=(0, 17.88, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    p1 = b.Plane(origin=(0, 24.0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    boot = b.loft(
        [
            p0.offset(-5.38) * b.RectangleRounded(11.90, 1.6, 0.38),
            p0 * b.RectangleRounded(11.90, 1.6, 0.38),
            p1 * b.Circle(2.50),
        ],
        ruled=True,
    )
    m.add(
        "J4_F",
        "U",
        f,
        boot,
        "馬達六線出線整束區",
        "BUY",
        COPPER,
        0.30,
        "P4847_SUB",
        "組內",
        "原廠軟線先保持扁排，於側板窗外收成線束，整束外廓需核實",
        "plug",
    )
    m.anchors.append(["J4P", "U", at(f, [0.0, 24.0, 0.0]), f[:3, 1]])
    # Combined upper cross member, thrust pad and motor landing. Lower to upper thread reaction.
    st = cub(-15, 15, 7.25, 32.75, 106, 116, 1.5)
    st += cub(-15, 15, 5, 12.25, 114.25, 123.05, 1.2) + cub(
        -15, 15, 1.1, 7.15, 119.4, 123.05, 0.85
    )
    st += cyl([0, YMOT, 121.225], Z, 3.65, 13.32) + cub(
        -13.32, 13.32, YMOT, 7, 119.4, 123.05
    )
    st = cut(st, [0, YSC, 110.0], Z, 4.505)
    st = cut(st, [0, YMOT, 122.0], Z, 3.65)
    for x, y, _ in patt:
        st = cut(st, [x, YMOT + y, 121], Z, 1.65)
        st -= b.Pos(float(x), float(YMOT + y), 122.20) * b.Cone(1.45, 3.15, 1.7)
        m.bolt(
            "U10_M" + ("L" if x < 0 else "R"),
            "U",
            WU,
            [x, YMOT + y, 122.9],
            Z,
            3,
            8,
            3.5,
            "J4_M",
            6,
            "CS",
            "90 度平頭 DIN 7991 Ø6，上表面下沉 0.15，長度從頭頂計，螺孔上限6",
        )
    for sg in [-1, 1]:
        st = holes(st, [(sg * 11, y, 111) for y in (12.9, 27.1)], X, 2, 8.01)
    st = holes(st, [(0, YSC + d, 110.0) for d in (-9.42, 9.42)], Z, 2.01, 8.01)
    m.add(
        "U10",
        "U",
        WU,
        st,
        "馬達台與雙向推力座",
        "6061",
        AL,
        notes="馬達凸緣避讓；兩側 M4 深8；導向孔深8；推力基準整面精銑",
    )
    m.add(
        "U11",
        "U",
        WU,
        cyl([0, YSC, 111], Z, 9.95, 4.5, 3.015),
        "6×9 滑動軸套",
        "Cu",
        BRONZE,
        code="U11",
        process="車削",
        role="bearing",
    )
    thbearing(m, "U12A", 101.0, 1)
    thbearing(m, "U12B", 116.0, -1)
    # Shaft thread, turned 6 mm seat, D-flat and terminal M5 thread / locking nut
    sc = TSC = WU @ mat([0, YSC, 0])
    sh = (
        cyl([0, 0, 65.75], Z, 70.5, 4.0)
        + cyl(Z * 99.80, Z, 2.40, 5.6)
        + cyl(Z * 111, Z, 20.0, 3.0)
        + dshape(3.0, 2.32, 121.0, 131.62)
        + cyl(Z * 135.32, Z, 7.40, 2.49)
    )
    m.add(
        "U13",
        "Power",
        sc,
        sh,
        "Tr8×1.5 右旋單頭螺桿",
        "SCM",
        STEEL,
        code="U13",
        process="車銑",
        notes="外徑表示名義牙頂，Z30.5–98.5 有效牙；一體 Ø11.2 軸肩 Z98.6 至 101，Ø6 座、D 端和 M5×0.8 端牙。",
        role="drive",
    )
    # output wheel, positive flat and retaining hardware
    mt = sc @ mat(Z * 123.62)
    m.add(
        "U14",
        "Power",
        mt,
        screwgear(),
        "55 齒輪／D 孔承壓輪轂",
        "SCM",
        BRONZE,
        code="U14",
        process="滾齒",
        notes="模數 0.8，20°，變位係數 −0.18，齒寬8，Ø6.05 D 孔，軸心至平面 2.36，底凸台2.62",
        role="drive",
    )
    m.add(
        "U15",
        "Power",
        sc,
        cyl([0, 0, 132.02], Z, 0.80, 5.0, 2.65),
        "M5 調整墊片",
        "SS",
        AL,
        code="M5plain",
        process="標準件",
        role="fastener",
    )
    nut = b.extrude(b.RegularPolygon(8 / math.sqrt(3), 6), amount=5.0) - cyl(
        [0, 0, 2.5], Z, 6, 2.5
    )
    m.add(
        "U16",
        "Power",
        sc @ mat(Z * 132.42),
        nut,
        "M5 薄防鬆帽",
        "SS",
        GUN,
        code="M5lock",
        process="標準件",
        role="fastener",
        notes="不可壓死兩組軸承；試配調整墊片，定位完成後做防鬆",
    )
    m.add(
        "U17",
        "Pinion",
        WU @ mat([0, YMOT, 123.62]),
        drivegear(),
        "15 齒 D 孔一體支承短軸",
        "SCM",
        TEAL,
        code="U17",
        process="滾齒",
        notes="模數0.8，20°，變位係數 +0.18，齒寬8。入口 Ø4.10 深0.90，D 盲孔深8.43，平面距1.54，Ø5 導向延伸，內圈承台 Ø5.90",
        role="drive",
    )
    # Removable upper pilot bearing cassette
    cap = cub(-15, 15, YMOT - 6.7, YMOT + 6.7, 134.43, 139.35, 1.55)
    cap = cut(cap, [0, YMOT, 136.25], Z, 5, 4.5)
    cap = cut(cap, [0, YMOT, 138.99], Z, 4.30)
    for sg in [-1, 1]:
        cap = cut(cap, [sg * 11.8, YMOT, 136.95], X, 1.25, 6.41)
    m.add(
        "U18",
        "U",
        WU,
        cap,
        "小齒輪軸外支承座",
        "6061",
        AL,
        notes="兩側 M2.5，內孔 Ø8.60 貼外圈。MR105ZZ 預留裝入面",
    )
    for j, (a, b1, owner, c) in enumerate(
        [(5, 4.16, "U", GUN), (4.02, 3.35, "U", STEEL), (3.33, 2.50, "Pinion", BRONZE)]
    ):
        m.add(
            "U19_" + str(j),
            owner,
            WU,
            cyl([0, YMOT, 136.5], Z, 4.0, a, b1),
            "MR105ZZ 支承軸承",
            "BUY",
            c,
            0.42,
            "MR105ZZ" if j == 0 else "MR105_SUB",
            "外購" if j == 0 else "組內",
            "Ø5／10／4，回核實際槽與游隙",
            "bearing",
        )


def carriage(m):
    a, bp, zz, k = law(0)
    # Two anti-rotation guides, bearing lands in upper block and lower perforated tie
    for sg in [-1, 1]:
        m.add(
            "U20" + ("A" if sg > 0 else "B"),
            "U",
            WU,
            cyl([0, YSC + sg * 9.42, 71.6], Z, 84.0, 2.0),
            "Ø4×84 磨光導柱",
            "SCM",
            AL,
            code="U20",
            process="標準件",
            notes="端座配合另定，兩柱平行裝配，預留磨耗量",
        )
    q = cub(-4.85, 4.85, 1, 32.85, 29.25, 35.25, 1.0)
    q += cub(-15, 15, -9.0, 4.0, 29.25, 35.25, 1.0)
    q = cut(q, [0, YSC, 32], Z, 4.16)
    q = holes(q, [(0, YSC + sg * 9.42, 32) for sg in [-1, 1]], Z, 2.01)
    for sg in [-1, 1]:
        q = cut(q, [sg * 11, -2.5, 32.25], X, 1.5, 8.01)
    m.add(
        "U21",
        "U",
        WU,
        q,
        "導桿下橫梁",
        "6061",
        TEAL,
        notes="Ø8.32 為螺桿自由端讓孔，兩側 M3，兩導柱裝配實測",
    )
    # Bronze nut guided on both pins. The trunnions are integral, not a pin crossing the leadscrew.
    q = cub(-5.2, 5.2, -12.40, 12.40, -9, 9, 1.6)
    q = holes(q, [(0, sg * 9.42, 0) for sg in [-1, 1]], Z, 2.04)
    for sg in [-1, 1]:
        q += cyl([sg * 6.7, 0, 0], X, 3.38, 3.0)
        q = cut(q, [sg * 6.69, 0, 0], X, 1.0, 3.41)
    q = cut(q, [0, 0, 0], Z, 4.015)
    m.add(
        "U22",
        "Slide",
        WU @ mat(a),
        q,
        "雙耳一體青銅螺帽滑座",
        "Cu",
        BRONZE,
        process="車銑",
        role="drive",
        notes="Tr8×1.5 右旋有效牙長 18，Ø8.03 只表示配合。左右軸端盲孔 M2 深3.4",
    )
    # rod sides on corresponding trunnions
    plane = WU @ rodmat(a, bp)
    for s in [-1, 1]:
        t = "I" if s < 0 else "O"
        x = s * 6.85
        h = organic([((0, 0), (0, RODL), 5.2, 5.35)], 1)
        mv = plane @ yz(x - 1.45)
        sh = slab(h, mat(), 2.9, [(0, 0, 3.035), (0, RODL, 3.035)])
        m.add(
            "U23" + t,
            "Link",
            mv,
            sh,
            "連桿 65.5 mm",
            "SCM",
            STEEL,
            code="U23",
            process="板件 CNC",
            notes="兩片同規，磨銷配孔，去毛刺，潤滑與磨耗實測",
        )
        # recessed retainers: outside is against upper arm space and must not foul crank
        m.add(
            "U24" + t,
            "Slide",
            WU,
            cyl(a + X * (s * 8.79), X, 0.8, 4.0, 1.08),
            "耳軸端擋片",
            "SS",
            AL,
            code="U24",
            process="車削",
            role="fastener",
        )
        m.bolt(
            "U24" + t + "B",
            "Slide",
            WU,
            a + X * (s * 9.19),
            s * X,
            2,
            4,
            0.8,
            "U22",
            3.4,
            "LOW",
            "有效牙深核實，底部餘量 0.2",
        )
    # U23s held apart by spacer on the moving crank pin
    m.add(
        "U25",
        "E",
        WU,
        cyl(bp, X, 10.72, 4.15, 3.03),
        "連桿間隔套",
        "SS",
        STEEL,
        code="U25",
        process="車削",
    )
