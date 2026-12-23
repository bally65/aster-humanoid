# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Closed keep-out solids fitted to catalogue mounting datums.
Exposed port, front pilot, dowels and installation bores are not visual-only decals.
No third party BRep embedded. Rotor and stator are separate rigid groups."""

import build123d as b
from core import AL, BRONZE, DARK, PT, box, circ, cub, cut, cyl, holes, slab, yz
from geometry import WF, X, Y, Z, at, mat, rodmat, rz
from shapely.geometry import Polygon

RS0out = circ(13.5, 6, 30)
RS0back = circ(19, 4, 45)
RS0pins = circ(12.23, 3)
RS3out = circ(15.18, 6, 30)
RS3back = circ(49, 8, 22.5)
# Front plate Y-Z coordinates derived from RS04-20261030.stp. OEM output Z is positive outboard.
CLK = 60.0
RS4fixed = circ(53.0, 10, 21.0 + CLK)
RS4out = [p for j, p in enumerate(circ(18.0, 12)) if j % 4 != 0]
RS4pins = circ(17.93, 3)
RS5out = circ(12, 6)
RS5back = circ(19.25, 4, 37)
RS5pins = circ(9.5, 3, 30)


def cpart(
    H,
    ref,
    group,
    T,
    o,
    name,
    weight,
    c,
    sku,
    role="drive",
    note="採型錄外形及安裝面，馬達內部省略",
):
    H.add(
        ref,
        group,
        T,
        o,
        name,
        "BUY",
        c,
        weight,
        sku,
        "組內" if sku.endswith("_SUB") else "外購",
        note,
        role,
    )


def qdd(H, j, M, model, up, down):
    # Local z=0 is front output. Motor extends along +Z, mounting faces point -Z.
    if model == 3:
        T = 83 - 26.4
        rr = 53
        rd = 23.5
        st = 2.5
        front = RS3out
        rear = RS3back
        wt = 880
        dr = 2
        pin = []
        dep = 6
        # ring flange and rear cover diameters
        o = cyl(Z * (st + 42) / 2, Z, 42 - st, rr, rd + 0.15) + cyl(
            Z * (42 + T) / 2, Z, T - 42, 39.75
        )
        o = o + cyl(Z * (42 + 7.15) / 2, Z, 42 - 7.15, 24)
        o = holes(o, [(x, y, st + 4) for x, y in rear], Z, 2, 8.01)
        o = holes(o, [(x, y, st) for x, y in circ(36, 3)], Z, 2, 14)
    elif model == 0:
        T = 52
        rr = 28.5
        rd = 17.5
        st = 1
        front = RS0out
        rear = RS0back
        wt = 310
        dr = 1.5
        pin = RS0pins
        dep = 5
        o = cyl(Z * (st + T) / 2, Z, T - st, rr)
        o = cut(o, Z * 2.5, Z, rd + 0.18, 9.01)
        o = holes(o, [(x, y, T - 2) for x, y in rear], Z, 1.5, 4.01)
        o = holes(o, [(x, y, 4) for x, y in circ(25, 6)], Z, 1.5, 6.02)
        for sg in [-1, 1]:
            o -= box([sg * 27, 0, 45.7], [6, 15.8, 6.4])
    else:
        T = 44.5
        rr = 23
        rd = 15
        st = 0.5
        front = RS5out
        rear = RS5back
        wt = 191
        dr = 2
        pin = []
        dep = 3.5
        o = cyl(Z * (st + T) / 2, Z, T - st, rr)
        o = cut(o, Z, Z, rd + 0.2, 8.3)
        o = holes(o, [(x, y, T - 5) for x, y in rear], Z, 1.5, 10.01)
        o = holes(o, [(x, y, 3.99) for x, y in circ(20.75, 8, 22.5)], Z, 1.5, 7.01)
        o -= box([-21, 0, 38.3], [6.6, 13.8, 6.2])
    h = {3: 7, 0: 7, 5: 5}[model]
    rot = cyl(Z * h / 2, Z, h, rd)
    rot = holes(rot, [(x, y, dep / 2) for x, y in front], Z, dr, dep + 0.01)
    if pin:
        rot = holes(rot, [(x, y, 1.55) for x, y in pin], Z, 1.5, 3.11)
    rot = cut(rot, [0, 0, 0], Z, 4.5)
    if model == 5:
        for x, y in RS5pins:
            rot += cyl([x, y, -1.45], Z, 3.1, 2)
    k = f"RS0{model}"
    bodyM = M @ (mat(a=rz(-90)) if j == "J2" else mat())
    cpart(H, j + "_M", up, bodyM, o, k + " 電機減速驅動總成", wt * 0.9, DARK, k)
    cpart(
        H,
        j + "_O",
        down,
        M @ (mat(a=rz(30)) if j == "J3" else mat()),
        rot,
        k + " 轉動法蘭",
        wt * 0.1,
        BRONZE,
        k + "_SUB",
    )
    # port position, openings on radial directions
    if model != 3:
        for sg in [1, -1] if model == 0 else [-1]:
            rad = 28.5 if not model else 23
            h = 45.7 if not model else 38.3
            H.anchors.append(
                [
                    j + ("P" if sg > 0 else "N"),
                    up,
                    at(bodyM, [sg * (rad - 1), 0, h]),
                    bodyM[:3, 0] * sg,
                ]
            )
    else:
        H.anchors.append([j + "P", up, at(M, [39, 0, 50]), M[:3, 0]])


def pushrod(H, J, M, f):
    isE = J == "J4"
    body = "Ebody" if isE else "Wbody"
    rod = "Erod" if isE else "Wrod"
    a, bp, L, r = f(0)
    T = M @ rodmat(a, bp)
    if isE:
        # x = pin axis; y in this basis points anterior, z towards rod
        sk = Polygon(
            [
                (-10.5, 4.5),
                (25.5, 4.5),
                (25.5, 74.5),
                (3.5, 74.5),
                (3.5, 31.5),
                (-10.5, 31.5),
            ]
        )
        o = slab(sk, yz(-10), 20)
        case = 74.5
        end = 92.4
        wt = 95
        sku = "P16-50-256-12-P"
        H.anchors.append([J + "P", body, at(T, [0, 10.2, 74]), T[:3, 2]])
    else:
        o = cub(-7.6, 7.6, -7.5, 10.5, 4.5, 41.5, 1.25, Z)
        case = 41.5
        end = 77.5
        wt = 34
        sku = "L12-30-210-12-P"
        H.anchors.append([J + "P", body, at(T, [0, 8.1, 4.5]), -T[:3, 2]])
    o += cub(-4, 4, -4.5, 4.5, 0, 6) + cyl([0, 0, 0], X, 8, 4.5)
    o = cut(o, [0, 0, 0], X, 2.125)
    # square guide / rod bore
    o += cub(-6, 6, -6, 6, case - 0.2, end, 1)
    o = cut(o, Z * end, Z, 4.495, 2 * (end - 40))
    # leave physical bore from z40 to end, and rod overlap for all stroke positions
    tail = 41 + (L - (97.4 if isE else 82.5))
    if isE:
        tail = 41 + (L - 97.4)
    if not isE:
        tail = 42 + (L - 82.5)
    stem = cyl(Z * (tail + L - 5.0) / 2, Z, L - 5.0 - tail, 4.475)
    stem += cub(-3, 3, -4.5, 4.5, L - 6, L) + cyl(Z * L, X, 6, 4.5)
    stem = cut(stem, Z * L, X, 2.125)
    cpart(
        H,
        J + "_M",
        body,
        T,
        o,
        sku + " 電動推桿本體",
        wt * 0.85,
        PT,
        sku,
        note="原廠 STEP 安裝孔距，封閉殼體，導管及內伸段簡化",
    )
    cpart(H, J + "_O", rod, T, stem, sku + " 伸縮端", wt * 0.15, AL, sku + "_SUB")


def servo(H):
    # servo output is local +Y, axial distance between horn faces 37.25
    p = WF @ mat(-3.35 * Y)
    fb = 18.625
    back = -18.625
    o = cub(-12.36, 12.36, -16.6, 15.4, -10.11, 35.11, 1.9, Y)
    for x in [-10.25, 10.25]:
        for z in (8.30, 29.00):
            o = cut(o, [x, 13.4, z], Y, 1.0, 4.02)
        for z in (8.30, 32.75):
            o = cut(o, [x, -14.6, z], Y, 1.0, 4.02)
    o -= cub(-10, 10, -18, -11, 11.5, 18.5)
    for sg in [1, -1]:
        o = cut(o, [0, 16.9 * sg, 0], Y, 9.75, 6.1)
        disc = cyl([0, sg * (14 + fb) / 2, 0], Y, fb - 14, 9.6, 1.75)
        disc = holes(disc, [(x, 0, z) for x, z in circ(7, 4)], Y, 1)
        cpart(
            H,
            "J7_O" + ("P" if sg > 0 else "N"),
            "H",
            p,
            disc,
            "金屬舵盤／從動盤",
            3.0,
            BRONZE,
            "ST3215_SUB",
            note="PCD 14，孔螺紋及從動端同軸性實測",
        )
    cpart(
        H,
        "J7_M",
        "W",
        p,
        o,
        "ST3215 12 V 匯流排伺服",
        56,
        DARK,
        "ST3215",
        note="Waveshare 22414；內部、接頭凹位、凸台簡化，外形以尺寸圖控制",
    )
    H.anchors.append(["J7P", "W", at(p, [0, -14.8, 15]), p[:3, :3] @ -Y])


def bigpitch(m):
    # Right-handed axis set (Y,Z,X), origin at the end of the output flange.
    T = mat([76, 21, 1354]) @ yz(0)
    o = cyl(-20.0 * Z, Z, 39, 60.0) + cyl(-46.08 * Z, Z, 13.16, 47.1)
    o = cut(o, Z * (-1.5), Z, 25.16, 10.3)
    o = holes(o, [(x, z, -4.0) for x, z in RS4fixed], Z, 2.0, 7.02)
    o = holes(o, [(x, z, -36.5) for x, z in RS4fixed], Z, 2.0, 6.02)
    # Approximate the covered radial port on the opposite side with a reserved boss.
    aux = T @ mat(a=rz(75.0 + CLK))
    o += b.Rot(0, 0, 75.0 + CLK) * cub(46.6, 58.4, -4.0, 4.0, -49.5, -39.0, 0.95)
    w = cyl(-3.25 * Z, Z, 6.5, 25.0)
    w = holes(w, [(x, z, -3.25) for x, z in RS4out], Z, 2.5, 6.51)
    w = cut(w, [0, 0, 0], Z, 8.0)
    for x, z in RS4pins:
        w += cyl([x, z, 1.45], Z, 3.1, 3.0)
    p = T @ mat(a=rz(CLK - 105.0))
    o -= b.Rot(0, 0, CLK - 105.0) * cub(35.8, 51.0, -16.5, 16.5, -53.6, -40.2, 1.0)
    cpart(
        m,
        "J1_M",
        "BASE",
        T,
        o,
        "RS04 肩前抬 CAN 2.0",
        1280.0,
        DARK,
        "RS04",
        note="RS04-20261030，採安裝面與孔圓的保守外包。XT30 與 GH 合併占位，鐘向核實。",
    )
    cpart(
        m,
        "J1_O",
        "SP",
        T,
        w,
        "RS04 9 孔輸出轉盤",
        140.0,
        BRONZE,
        "RS04_SUB",
        note="PCD36，9×M5，另有三支 Ø6 銷。",
    )
    m.anchors.append(["J1P", "BASE", at(p, [41.0, 0, -46.0]), p[:3, 0]])
