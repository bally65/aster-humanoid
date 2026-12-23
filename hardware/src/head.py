# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""H01 bare metal head and fixed cervical carrier, in original B03 coordinates."""

from math import cos, radians, sin, sqrt

import build123d as b
from frame import HIGH, LOW, cyl, fore, skull, stock, thru
from neck import build as support


def collar(side):
    s = fore(32, -70, -62.0, 1588, 13.95) + fore(32, -72.4, -70.0, 1588, 15.5)
    s = s - fore(32, -74, -60, 1588, 10.75) - fore(32, -74, -71.4, 1588, 12.0)
    for a in (0, 90, 180, 270):
        s = s - fore(
            32 + 13.3 * cos(radians(a)), -74, -69, 1588 + 13.3 * sin(radians(a)), 0.78
        )
    if side < 0:
        s = b.mirror(s, about=b.Plane.YZ)
    return stock("H03_Optic_" + ("L" if side == 1 else "R"), s, "455966")


def side_port(side):
    q = thru(68.0, 79.65, 1, 1586, 11.95) + thru(79.65, 81.9, 1, 1586, 16.5)
    q = q - thru(64, 85, 1, 1586, 8.3) - thru(81.0, 85, 1, 1586, 10.1)
    for i in range(6):
        a = radians(i * 60 + 30.0)
        q = q - thru(79.65, 83, 1 + 13.5 * cos(a), 1586 + 13.5 * sin(a), 1.15)
    if side < 0:
        q = b.mirror(q, about=b.Plane.YZ)
    return stock("H04_Port_" + ("L" if side == 1 else "R"), q, "BA8049")


def screw(x, y, z, invert, number):
    # Original M3 nominal envelopes with socket recess, dimensions in mm.
    L = 10 if invert else 12
    shank = cyl(0, 0, -L, 0, 1.5) + cyl(0, 0, 0, 3, 2.75)
    shank -= b.Pos(0, 0, 1.35) * b.extrude(
        b.RegularPolygon(2.5 / sqrt(3), 6), amount=2.0
    )
    if invert:
        shank = b.Rot(180, 0, 0) * shank
    return stock(
        f"H0{6 if invert else 5}_M3x{L}_{number}", b.Pos(x, y, z) * shank, "46545F"
    )


def build():
    frame = skull()
    seat = support()
    frame.label = "H01_Cranium"
    seat.label = "H02_Cervical"
    parts = [frame, seat]
    for d in [-1, 1]:
        parts.extend([collar(d), side_port(d)])
    for j, (x, y) in enumerate(LOW):
        parts.append(screw(x, y, 1411, False, j + 1))
    for j, (x, y) in enumerate(HIGH):
        parts.append(screw(x, y, 1510, True, j + 1))
    return b.Compound(children=parts, label="ASTER_H01")
