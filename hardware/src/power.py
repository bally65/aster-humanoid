# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Move the heavy pack near the pelvis and carry the computer off the lower thoracic rib.
All power parts are sealed keepouts. This model is not a BMS, PCB or executable wiring design."""

import math

import build123d as b
import numpy as np
from core import (
    AL,
    BRONZE,
    COPPER,
    DARK,
    GUN,
    TEAL,
    box,
    cub,
    cut,
    cyl,
    organic,
    slab,
    xz,
    yz,
)
from geometry import X, Y, Z, mat, rz, v
from lower import pmetal, remove, stock
from shapely.affinity import rotate, translate
from shapely.geometry import Polygon

PACK = v(0.0, -8.0, 855.0)
CPU = v(52.0, -23.0, 1201.0)
TRAY = (75.0, 162.0, 60.0)
COMPUTER = (42.0, 95.0, 63.0)
POSTS = [(35.0, -89.0), (96.0, -53.0), (64.0, 28.0)]


def rail(m, sg, tag):
    # Short shelf over the lower plate pads keeps the slide clear of all four bolt heads.
    prof = Polygon(
        [
            (30.5, 818.0),
            (43.0, 818.0),
            (43.0, 893.50),
            (54.0, 893.50),
            (54.0, 898.5),
            (39.9, 898.5),
            (39.9, 892.25),
            (31.0, 892.25),
            (31.0, 889.0),
            (39.9, 889.0),
            (39.9, 821.25),
            (30.5, 821.25),
        ]
    )
    q = slab(prof, xz(75.0), 165.0)
    q = q - cub(28.0, 55.0, -92.0, -44.0, 893.5, 900.0)
    q = q - cub(28.0, 55.0, 52.0, 77.0, 893.5, 900.0)
    # Vent windows leave diagonal webs and solid ends for a removable rear cross latch.
    window = (
        Polygon([(-73.0, 829.0), (-32.0, 829.0), (-72.0, 881.0)])
        .buffer(-3.0)
        .buffer(3.0)
    )
    for j in range(3):
        p = translate(window, 46 * j, 0.0)
        for s in (p, rotate(p, 180.0, origin=(-50.0 + 46 * j, 855.0))):
            q -= slab(s, yz(38.0), 7.0)
    q += cub(39.90, 47.10, 61.0, 75.0, 834.0, 854.0, 1.8, Y)
    q = cut(q, [43.5, 70.0, 844.0], Y, 1.5, 10.02)
    # Internal stop at front. The normal service direction is posterior (+Y).
    q += cub(30.5, 43.0, -91.0, -89.65, 821.0, 890.0)
    for y in (-30.0, 38.0):
        q = cut(q, [48.0, y, 897.0], Z, 2.22)
    if sg < 0:
        q = b.mirror(q, about=b.Plane.YZ)
    pmetal(
        m,
        "B01" + tag,
        "PI",
        q,
        "骨盆抽屜軌 " + tag,
        TEAL,
        "6061",
        "配 2×M4 連接 P03。M3×10 後端卡榫。開窗邊倒圓。配對磨削、裝配後查驗插入阻力。",
    )


def pack(m):
    low = [row for row in m.screws if row["id"].startswith("P03_D")]
    remove(m, [x["id"] for x in low])
    for sg, tag in [(-1, "R"), (1, "L")]:
        rail(m, sg, tag)
    for s in low:
        p = np.asarray(s["seat"]) - 5.0 * Z
        m.bolt(
            "B01_" + s["id"],
            "PI",
            mat(),
            p,
            -Z,
            4.0,
            20.0,
            11.50,
            s["into"],
            12.0,
            "SH",
            "5 mm 軌肩加 6.5 mm 骨盆底板，取代原先的 M4×16。",
        )
    # Manufacturer pack only. No exposed cells, contact pads or inferred internal pack geometry.
    stock(
        m,
        "B02",
        "Pack",
        box(PACK, TRAY, 2.0),
        "LiTech 13S1P 封裝電池",
        1500.0,
        "LP13S1P2A16AL001",
        GUN,
        "battery",
        "46.8 V、4.2 Ah、196.56 Wh。原廠 1.5±0.1 kg。150 mm 引線方向、滿電電壓、保護與外廓待圖確認。",
    )
    q = cub(-39.3, 39.3, -89.0, 73.0, 821.55, 888.45, 2.2, Y)
    q -= cub(-38.0, 38.0, -91.0, 75.0, 823.75, 886.25, 1.15, Y)
    q -= cub(-27.0, 27.0, -94.0, 80.0, 886.0, 892.0)
    for y in (-61.0, -10.0, 41.0):
        q -= cub(-28.0, 28.0, y - 19.0, y + 19.0, 820.0, 825.0, 6.0)
    pmetal(
        m,
        "B03",
        "Pack",
        q,
        "可抽出隔離托盤",
        BRONZE,
        "GF",
        "外殼與軌道間工作間隙依樣品配磨。絕緣、防火、熱路與衝擊條件待試。",
        "絕緣板成型",
    )
    for sg, tag in [(-1, "R"), (1, "L")]:
        for vs, tc in [(1, "T"), (-1, "B")]:
            pmetal(
                m,
                "B04" + tag + tc,
                "Pack",
                box([sg * 32.4, -8.0, 855.0 + vs * 30.625], [8.0, 148.0, 1.25], 1.8),
                "隔振墊條",
                AL,
                "PU",
                "試件為幾何預留。耐溫阻燃等級、壓縮量待測。",
                "裁切貼合",
            )
    # Gland and lead-dress allowance. Output routed along the pack lid, then disconnected before removal.
    stock(
        m,
        "B05",
        "Pack",
        cub(-22.0, 22.0, 33.0, 73.0, 885.0, 892.0, 2.8),
        "線尾轉向與防扯空間",
        0.0,
        "LP13S1P2A16AL001_SUB",
        COPPER,
        "clearance",
        "出線鐘位須原廠核對。此處僅作線束保留，不是可接電的配線。",
    )
    stock(
        m,
        "B06",
        "Pack",
        cub(-15.0, 15.0, 56.0, 74.0, 892.0, 903.5, 1.5),
        "XT30U 及護套拔出空間",
        0.0,
        "LP13S1P2A16AL001_SUB",
        DARK,
        "clearance",
        "斷電、隔離、驗電、拔線後才可抽出，禁止當作熱插拔。",
    )
    latch = cub(-46.7, 46.7, 75.0, 78.0, 836.5, 851.5, 3.0, Y)
    latch -= cub(-17.0, 17.0, 74.0, 79.0, 840.0, 848.0, 3.95, Y)
    for i, sg in enumerate((-1, 1)):
        p = v(sg * 43.5, 78.0, 844.0)
        latch = cut(latch, p, Y, 1.68)
        m.bolt(
            "B07_F" + str(i + 1),
            "Latch",
            mat(),
            p,
            Y,
            3.0,
            10.0,
            3.0,
            "B01" + ("R" if sg < 0 else "L"),
            10.0,
            "LOW",
            "先固定電池再鎖此件。斷電後反向維修。",
        )
        pmetal(
            m,
            "B08_" + str(i + 1),
            "Latch",
            box([sg * 28.0, 74.0, 844.0], [15.0, 2.0, 12.0], 1.4, Y),
            "止滑緩衝墊",
            DARK,
            "PU",
            proc="裁切貼合",
        )
    pmetal(
        m,
        "B07",
        "Latch",
        latch,
        "後抽電池鎖條",
        BRONZE,
        "6061",
        "雙 M3 低頭。須二次防脫，未通過衝擊試驗前不得移動承載。",
    )


def host(m):
    stock(
        m,
        "CPU1",
        "Compute",
        box(CPU, COMPUTER, 1.5, X),
        "reComputer Mini J3011 主機",
        345.0,
        "J3011-mini",
        GUN,
        "compute",
        "無擴充板型。風扇面朝外，外廓含風扇，12–54 V。對實機檢查接頭與風道。",
    )
    # Two slide-through padded hoops under an isolated rib carrier.
    for j, y in enumerate((-58.0, 10.0)):
        sh = cub(26.0, 78.0, y - 5.0, y + 5.0, 1166.0, 1237.0, 2.0, Y)
        sh -= cub(30.5, 73.5, y - 5.1, y + 5.1, 1169.0, 1233.0, 1.0, Y)
        for i, x in enumerate((34.0, 70.0)):
            sh = cut(sh, [x, y, 1235.3], Z, 1.25, 3.42)
            m.bolt(
                f"EC11_{j}{i}",
                "BASE",
                mat(),
                [x, y, 1241.0],
                Z,
                2.5,
                7.0,
                4.0,
                "EC11_" + str(j),
                3.4,
                "SH",
                "上蓋板先與兩道抱箍組裝",
            )
        for x in (28.25, 75.75):
            if j == 0:
                sh = cut(sh, [x, -59.0, 1200.0], Y, 1.25, 8.02)
        if j == 1:
            for x in (26.0, 74.0):
                sh += cub(x, x + 4.0, 14.0, 27.5, 1173.0, 1182.0, 0.9, X)
                sh += cub(
                    x if x < 30.0 else 70.0,
                    34.0 if x < 30 else 78.0,
                    24.8,
                    27.5,
                    1173.0,
                    1182.0,
                    0.75,
                    X,
                )
        pmetal(
            m,
            "EC11_" + str(j),
            "BASE",
            sh,
            "主機抱箍 " + str(j + 1),
            TEAL,
            "6061",
            "上側兩處 M2.5 深3.4。內貼 0.50 薄墊，後端限位。",
        )
        for sg in (-1, 1):
            pmetal(
                m,
                "EC12_" + str(j) + "_" + str(sg + 1),
                "BASE",
                box([52.0, y, 1201.0 + sg * 31.75], [38.0, 9.6, 0.5]),
                "主機薄墊",
                AL,
                "PU",
                proc="裁切貼合",
            )
    # 95 mm dimension is along the insertion direction. I/O exit toward dorsal void.
    stock(
        m,
        "CPU2",
        "Compute",
        cub(38.0, 66.0, 24.50, 44.0, 1185.0, 1211.0, 2.2, Y),
        "後端 XT30 及資料線退出區",
        0.0,
        "J3011-mini_SUB",
        COPPER,
        "clearance",
        "外接頭與轉接線保留，原廠接口位置需對樣。無擴充板。",
    )
    clip = cub(26.0, 78.0, -74.0, -71.0, 1195.0, 1205.0, 2.0, Y)
    for i, x in enumerate((28.25, 75.75)):
        clip += cyl([x, -67.0, 1200.0], Y, 8.0, 2.20)
        clip = cut(clip, [x, -70.0, 1200], Y, 1.38)
        m.bolt(
            "EC13_B" + str(i + 1),
            "Clip",
            mat(),
            [x, -74.0, 1200.0],
            -Y,
            2.5,
            18.0,
            11.0,
            "EC11_0",
            8.0,
            "SH",
            "退出主機前解除",
        )
    pmetal(
        m,
        "EC13",
        "Clip",
        clip,
        "主機前擋",
        BRONZE,
        "6061",
        "兩個一體距柱。退出方向 −Y。",
    )
    # Three existing unthreaded rib holes. Offsets approved only after collision and access checks.
    H = (34.0, -58.0)
    K0 = (70.0, -58.0)
    W1 = (70.0, 10.0)
    W2 = (34.0, 10.0)
    g = organic(
        [
            (H, K0, 4.0),
            (K0, W1, 4.0),
            (W1, W2, 4.0),
            (W2, H, 4.0),
            (POSTS[0], H, 5.0, 4.0),
            (POSTS[1], K0, 5.0, 4.0),
            (POSTS[2], W1, 5.0, 4.0),
            (H, W1, 3.5),
        ],
        3.0,
    )
    h = slab(
        g,
        mat(Z * 1237.0),
        4.0,
        [(x, y, 1.36) for x, y in (H, K0, W1, W2)] + [(x, y, 1.65) for x, y in POSTS],
    )
    pmetal(
        m,
        "EC10",
        "BASE",
        h,
        "左胸下層三點掛架",
        BRONZE,
        "6061",
        "用下肋三孔。孔距依 C02L1，先鎖抱箍。",
    )
    for i, (x, y) in enumerate(POSTS):
        s = cyl([x, y, 1251.5], Z, 21.0, 4.25)
        s = cut(s, [x, y, 1245.0], Z, 1.5, 8.02)
        s = cut(s, [x, y, 1257.0], Z, 1.50, 10.02)
        pmetal(
            m,
            "EC14_" + str(i),
            "BASE",
            s,
            "胸肋吊柱",
            AL,
            "6061",
            "Ø8.5 長21，上M3深10，下M3深8。",
            "車削",
            code="EC14",
        )
        m.bolt(
            "EC10_B" + str(i),
            "BASE",
            mat(),
            [x, y, 1237.0],
            -Z,
            3.0,
            10.0,
            4.0,
            "EC14_" + str(i),
            8.0,
        )
        if i == 2:
            m.bolt(
                "EC10_T" + str(i),
                "BASE",
                mat(),
                [x, y, 1270.0],
                Z,
                3.0,
                16.0,
                8.0,
                "EC14_" + str(i),
                10.0,
            )
    p0, p1 = np.array(POSTS[:2])
    dist = np.linalg.norm(p1 - p0)
    mm = mat([65.5, -71.0, 1274.0], rz(math.degrees(math.atan2(36.0, 61.0))))
    pc = cub(-39.5, 39.5, -13.5, 20.5, 0.0, 1.6, 2.75)
    for i, (x, y) in enumerate(POSTS[:2]):
        pc = cut(pc, [(-0.5 if i == 0 else 0.5) * dist, 0.0, 0.0], Z, 1.65)
        pmetal(
            m,
            "EC16_" + str(i),
            "BASE",
            cyl([x, y, 1272.0], Z, 4.0, 3.0, 1.61),
            "絕緣支柱",
            AL,
            "GF",
            "4 mm，電氣爬電距離需另核。",
            "車削",
            code="EC16",
        )
        m.bolt(
            "EC15_B" + str(i),
            "BASE",
            mat(),
            [x, y, 1275.6],
            Z,
            3.0,
            22.0,
            13.6,
            "EC14_" + str(i),
            10.0,
            "SH",
            "夾 1.6板＋4柱＋8肋，注意禁布銅區",
        )
    pmetal(
        m,
        "EC15",
        "BASE",
        pc,
        "穩壓板外框",
        TEAL,
        "GF",
        "配 TEN 60-4815WIN 及保護。僅外形與固定孔，沒有佈線或製板檔。",
        "電控佔位",
        mm,
    )
    stock(
        m,
        "DC24",
        "BASE",
        cub(-25.4, 25.4, -9.2, 16.2, 1.6, 11.8, 0.9),
        "18–75 V 至 24 V 隔離模組",
        32.0,
        "TEN60-4815WIN",
        GUN,
        "compute",
        "TRACO 60 W 封裝。額定供電需驗證環境溫度、啟動、負載、浪湧與散熱。",
        mm,
    )
