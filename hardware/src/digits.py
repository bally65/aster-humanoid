# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Finger FK. Values are angle targets in degrees. Five independent winders, underactuated phalanges."""

import numpy as np
from geometry import WG, joints, mat, rx, ry, rz

# digit order thumb, index, middle, ring, little. Local Z points proximally.
DIG = ["拇", "食", "中", "環", "小"]
YL = [-25.15, -15.35, -3.50, 8.2, 20.0]
XL = [-9.5, 1, 1, 1, 1]
SPLAY = [0.0, 1.75, -0.75, -3.0, -6.35]
LENS = [
    [23.0, 19.0],
    [24.0, 17.0, 13.0],
    [28.0, 20.0, 15.0],
    [25.0, 17.0, 13.0],
    [21.5, 12.5, 10.5],
]
ROOTZ = [-55.8] + [-85.8] * 4
# machined motor face -> shaft goes down. x-direction +4.5 spaced fasteners along Y
MOTOR = [(-9.50, -17.50), (4.5, -23.95), (4.5, -9.95), (4.5, 4.05), (4.5, 18.05)]
PILLARS = [(-10.6, -11.15), (15.6, -10.0), (15.6, 9.6)]
TOPS = [(-10.6, -18.5)] + PILLARS[1:]


def base(i):
    return WG @ mat(
        [XL[i], YL[i], ROOTZ[i]], (ry(-4.4) @ rz(180)) if i == 0 else rx(SPLAY[i])
    )


def initial(i, j):
    return base(i) @ mat([0, 0, -sum(LENS[i][:j])])


def neutral():
    return [[0.0] * len(q) for q in LENS]


def motion(d, curls):
    for i, C in enumerate(curls):
        tr = d["H"]
        for j, q in enumerate(C):
            f = initial(i, j)
            tr = tr @ f @ mat(a=ry(q)) @ np.linalg.inv(f)
            d[f"D{i}{j}"] = tr
    return d


def fk(q, curls=None):
    return motion(joints(q), neutral() if curls is None else curls)
