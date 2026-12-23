# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""ASTER H01. The head is a rigid metal fit study. All dimensions mm in R2 coordinates.
X is robot left, -Y forward, Z up. No actuator or compliant surface is represented.
"""

import time
from pathlib import Path

import build123d as b

BASE = Path(__file__).resolve().parents[1]
PLINTH = 1405.0
SEAT = 1516.0
LOW = [(x, y) for x in (-6.0, 6.0) for y in (-4.0, 24.0)]
HIGH = [(x, y) for x in (-12.0, 12.0) for y in (-4.0, 24.0)]
# z, transverse semi-axis, sagittal semi-axis, sagittal offset. Rear spline seam.
CROSS = [
    (1470, 15, 13, -54),
    (1488, 35, 41, -33),
    (1516, 52, 67, -13),
    (1544, 66, 86, 0),
    (1577, 76, 96, 4),
    (1611, 79, 97, 6),
    (1643, 73, 88, 7),
    (1671, 57, 69, 9),
    (1690, 35, 43, 9),
    (1698, 16, 20, 8),
    (1700, 6, 8, 8),
]
GAUGE = 3.2


def stock(key, s, c="A5B9C4"):
    solids = s.solids()
    if not s.is_valid or len(solids) != 1 or solids[0].volume < 1e-4:
        raise ValueError((key, len(solids), s.is_valid))
    s = solids[0]
    s.label = key
    s.color = b.Color(*[x / 255.0 for x in bytes.fromhex(c)])
    return s


def box(x0, x1, y0, y1, z0, z1, r=0):
    a = b.Box(x1 - x0, y1 - y0, z1 - z0)
    if r:
        a = b.fillet(a.edges().filter_by(b.Axis.Z), r)
    return b.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * a


def cyl(x, y, lo, hi, r):
    return b.Pos(x, y, (lo + hi) * 0.5) * b.Cylinder(r, hi - lo)


def thru(x0, x1, y, z, r):
    return b.Pos(0.5 * (x0 + x1), y, z) * b.Rot(0, 90, 0) * b.Cylinder(r, x1 - x0)


def window(axis, lo, hi, knots):
    pts = []
    for u, v in knots:
        p = [u, v]
        p.insert(axis, lo)
        pts.append(tuple(p))
    edge = b.Edge.make_spline(pts, periodic=True)
    face = b.Face(b.Wire([edge]))
    d = [0, 0, 0]
    d[axis] = hi - lo
    return b.Solid.extrude(face, tuple(d))


def half(knots):
    return knots + [(-x, z) for x, z in reversed(knots) if x]


def oval(inner=False):
    sections = []
    for z, x, y, offset in CROSS:
        if inner:
            if z == 1470:
                z = 1474
                x = 13
                y = 11
            elif z == 1698:
                z = 1696
                x = 12
                y = 14
            elif z == 1700:
                continue
            else:
                x -= GAUGE
                y -= GAUGE
        pl = b.Plane(origin=(0, offset, z), x_dir=(0, 1, 0), z_dir=(0, 0, 1))
        sections.append(b.Wire.make_ellipse(y, x, plane=pl))
    return b.Solid.make_loft(sections)


def fore(x, start, stop, z, r):
    return (
        b.Pos(x, (stop + start) / 2, z) * b.Rot(90, 0, 0) * b.Cylinder(r, stop - start)
    )


def skull(log=False):
    now = time.time()

    def debug(k, x):
        if log:
            print(
                k,
                round(time.time() - now, 2),
                x.is_valid,
                len(x.solids()),
                round(x.volume, 2),
                flush=True,
            )
        assert len(x.solids()) == 1 and x.is_valid, k
        return x.solids()[0]

    outer = debug("outer", oval())
    shell = debug("shell", outer - oval(True))
    shell = debug("throat", shell - box(-101, 101, -36, 135, 1390, SEAT))
    # A machined horizontal saddle connects the two sides without a cantilever from the jaw.
    inner = box(-61, 61, -23, 43, SEAT, SEAT + 5)
    shell = debug("deck", shell + (inner & outer))
    outerA = thru(67, 79.65, 1, 1586, 19)
    boss = outerA + (b.mirror(outerA, about=b.Plane.YZ))
    shell = debug("temple", shell.fuse(*boss.solids()))

    def cutcm(k, obj):
        nonlocal shell
        shell = debug(k, shell - obj)

    cutcm("ear bore", thru(-91, 91, 1, 1586, 12.0))
    # Temporal truss. Preserve the orbit/cheek rim and two sweeping load paths to the crown.
    for n, p in enumerate(
        [
            [
                (-43, 1602),
                (-47, 1626),
                (-35, 1645),
                (-8, 1657),
                (10, 1657),
                (15, 1649),
                (6, 1629),
                (-7, 1613),
                (-26, 1602),
            ],
            [
                (15, 1612),
                (29, 1644),
                (39, 1648),
                (54, 1638),
                (68, 1616),
                (68, 1605),
                (49, 1590),
                (31, 1587),
                (23, 1594),
            ],
            [
                (25, 1574),
                (47, 1578),
                (64, 1587),
                (71, 1580),
                (66, 1560),
                (50, 1542),
                (28, 1531),
                (19, 1534),
                (17, 1550),
            ],
            [
                (-42, 1582),
                (-31, 1590),
                (-23, 1581),
                (-18, 1569),
                (-2, 1557),
                (5, 1540),
                (-1, 1530),
                (-24, 1535),
                (-41, 1551),
            ],
        ]
    ):
        cutcm("temporal" + str(n), window(0, -118, 118, p))
    for sign in [1, -1]:
        flip = lambda p: [(x * sign, y) for x, y in p]
        cutcm(
            "orbit",
            window(
                1,
                -137,
                -51,
                flip(
                    [
                        (7, 1587),
                        (11, 1599),
                        (25, 1606),
                        (47, 1608),
                        (58, 1602),
                        (59, 1591),
                        (49, 1578),
                        (32, 1571),
                        (15, 1575),
                    ]
                ),
            ),
        )
        cutcm(
            "cheek",
            window(
                1,
                -130,
                -49,
                flip(
                    [
                        (14, 1557),
                        (29, 1558),
                        (44, 1563),
                        (53, 1561),
                        (47, 1546),
                        (34, 1531),
                        (24, 1524),
                        (18, 1533),
                    ]
                ),
            ),
        )
        cutcm(
            "forehead",
            window(
                1,
                -140,
                -40,
                flip(
                    [
                        (8, 1623),
                        (23, 1619),
                        (43, 1625),
                        (53, 1635),
                        (48, 1640),
                        (30, 1645),
                        (12, 1664),
                        (6, 1651),
                    ]
                ),
            ),
        )
        cutcm(
            "rear",
            window(
                1,
                48,
                150,
                flip(
                    [
                        (6, 1560),
                        (12, 1546),
                        (28, 1547),
                        (44, 1561),
                        (53, 1585),
                        (47, 1599),
                        (30, 1606),
                        (12, 1595),
                    ]
                ),
            ),
        )
        cutcm(
            "rear-upper",
            window(
                1,
                47,
                140,
                flip(
                    [
                        (6, 1612),
                        (12, 1606),
                        (31, 1615),
                        (45, 1621),
                        (49, 1633),
                        (36, 1654),
                        (16, 1661),
                        (8, 1653),
                    ]
                ),
            ),
        )
        cutcm(
            "roof",
            window(
                2,
                1654,
                1730,
                flip(
                    [
                        (8, -36),
                        (15, -48),
                        (29, -43),
                        (40, -25),
                        (43, 2),
                        (36, 32),
                        (19, 54),
                        (10, 48),
                        (7, 12),
                    ]
                ),
            ),
        )
    for sg in (-1, 1):
        cutcm(
            "chin-web",
            window(
                1,
                -136,
                -56,
                [
                    (sg * x, z)
                    for x, z in [
                        (6, 1511),
                        (11, 1515),
                        (27, 1512),
                        (24, 1499),
                        (14, 1488),
                        (7, 1491),
                    ]
                ],
            ),
        )
    cutcm(
        "taper",
        window(
            1,
            -130,
            -56,
            half([(0, 1568), (4.4, 1556), (9, 1537), (9, 1528), (0, 1526)]),
        ),
    )
    cutcm(
        "chin",
        window(
            0,
            -83,
            83,
            [
                (-60, 1535),
                (-47, 1539),
                (-40, 1523),
                (-44, 1509),
                (-52, 1500),
                (-57, 1508),
            ],
        ),
    )
    # Open seats for a pair of metal barrel inserts. The upper and lower
    # cradles terminate flush on the inside of the face hoop.
    for sg in (-1, 1):
        x = 32.0 * sg
        mount = fore(x, -70, -61, 1588, 19.2)
        for z in (1568.0, 1608.0):
            stem = fore(x, -93.0, -61.5, z, 4.85)
            mount = mount.fuse(*(stem & outer).solids())
        mount = mount - fore(x, -94, -60, 1588, 14.0)
        shell = debug("optical seat", shell.fuse(*mount.solids()))
    # Counterface and removal path for the two independent front bezels.
    for sg in (-1, 1):
        cutcm("service shoulder", fore(32.0 * sg, -136.0, -70.0, 1588.0, 16.15))
    cutcm("spine", cyl(0, 10, 1490, 1545, 13.0))
    for x, y in HIGH:
        cutcm("tap", cyl(x, y, 1514, 1525, 1.5))
    for sg in [-1, 1]:
        cutcm(
            "deck-web",
            window(
                2,
                1514,
                1526,
                [
                    (sg * x, y)
                    for x, y in [
                        (22, -9),
                        (32, -13),
                        (41, -4),
                        (41, 12),
                        (31, 24),
                        (23, 20),
                    ]
                ],
            ),
        )
    return stock("H01_Cranium", shell, "B4C4CE")
