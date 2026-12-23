# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""ASTER L3 geometry and design loads, chosen without moving S, E or W. Millimetres."""

import math

import numpy as np

# Mesh pitch line 28.0 plus machining / backlash allowance. Metric spur pair.
MOD = 0.80
ZN = 15
ZB = 55
SHIFT = 0.18
RED = ZB / ZN
R1 = MOD * ZN / 2
R2 = MOD * ZB / 2
ALPHA = math.radians(20.0)
GAP = 0.04
SC_LEAD = 1.5
MA = 3.75 * 0.0980665
GEAR_EFF = 0.92
THREAD_NM = 1.085
DRAG = 0.032  # design allowance; comparative published value 0.952 N m/kN
AXIAL = (MA * GEAR_EFF * RED - DRAG) / THREAD_NM * 1000
ROD_EFF = 0.94
XCR = 27.0
ANGLE = 36.0
YSC = 20.0
YMOT = YSC - R1 - R2 - GAP
RODL = 65.5


def crank(q, r=XCR, ang=ANGLE, y=YSC, l=RODL):
    t = np.radians(ang + np.asarray(q))
    u = r * np.sin(t)
    w = r * np.cos(t)
    off = y - u
    h = np.sqrt(l * l - off * off)
    z = w + h
    lev = u - w * off / h
    return u, w, z, lev, off / h


def law(q):
    y, z, s, l, t = crank(q)
    return np.array((0.0, YSC, s)), np.array((0.0, y, z)), s, l
