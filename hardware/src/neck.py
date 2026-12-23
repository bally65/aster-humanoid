# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""One rigid twin-web bridge. Both upper and lower seats are accessible across the open front."""

import build123d as b
from frame import HIGH, LOW, PLINTH, SEAT, box, cyl, stock, window


def bridge():
    lower = box(-28.5, 28.5, -11, 31, PLINTH, 1411.0, 5.0)
    lower = lower - cyl(0, 10, 1404, 1413, 8.8)
    for x, y in LOW:
        lower = lower - cyl(x, y, 1404, 1413, 1.72)
    for x in [-11.5, 11.5]:
        for y in [0, 20]:
            lower = lower - cyl(x, y, 1404, 1412, 4.1)
    upper = box(-31.0, 31.0, -12.0, 32.0, 1510.0, SEAT, 5.0) - cyl(
        0, 10, 1509, 1517, 13.0
    )
    for x, y in HIGH:
        upper = upper - cyl(x, y, 1508, 1518, 1.72)
    # Paired swept struts. A closed-loop profile runs into both end stocks.
    profile = [
        (-5.0, 1412),
        (3.0, 1410),
        (20.0, 1410),
        (26.0, 1413),
        (21.0, 1430),
        (22.0, 1454),
        (26.0, 1472),
        (29.0, 1495),
        (26.0, 1511),
        (9.0, 1511),
        (-6.0, 1508),
        (-2.0, 1495),
        (4.0, 1480),
        (2.0, 1461),
        (-3.0, 1435),
    ]
    web = window(0, 19.7, 25.4, profile) & box(18, 27, -12, 32, 1410.0, 1511.0)
    web = web - window(
        0,
        18.0,
        27.0,
        [
            (4.0, 1423),
            (12.0, 1419),
            (17.0, 1424),
            (15.0, 1441),
            (17.0, 1463),
            (11.0, 1469),
            (7.0, 1456),
        ],
    )
    web = web - window(
        0,
        18.0,
        27.0,
        [
            (13.0, 1479),
            (18.0, 1475),
            (23.0, 1487),
            (22.0, 1502),
            (9.0, 1505),
            (5.0, 1501),
        ],
    )
    back = window(
        1,
        19.6,
        24.0,
        [
            (-24.0, 1414),
            (-18.0, 1412),
            (-4.0, 1433),
            (0.0, 1435),
            (9.0, 1427),
            (21.0, 1412),
            (24.0, 1418),
            (9.0, 1442),
            (6.0, 1452),
            (15.0, 1475),
            (23.0, 1488),
            (21.0, 1497),
            (6.0, 1483),
            (0.0, 1474),
            (-9.0, 1487),
            (-22.0, 1499),
            (-22.0, 1488),
            (-10.0, 1467),
            (-5.0, 1449),
            (-14.0, 1432),
        ],
    )
    back = back - window(
        1, 18, 26, [(0.0, 1447), (2.4, 1454), (0.0, 1466), (-2.4, 1455)]
    )
    shape = lower.fuse(web, b.mirror(web, about=b.Plane.YZ), upper, back)
    return stock("H02_Cervical", shape, "506572")


def build():
    return bridge()
