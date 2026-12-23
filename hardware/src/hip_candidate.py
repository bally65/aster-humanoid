# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""R3 candidate: remove the lower bench tie and put stock inside the two upper webs.
Only for a leg, not the P09 fixture. Keep the milled register and M4 seats unchanged.
"""

import build123d as b
from foot_parts import good, rect
from ribs import reinforce, skin


def hip(key, prev, inside=10.5, outside=4.6, width=44.0, low=28.0):
    s = 1 if key == "P_L7" else -1
    arm = reinforce(key, prev, outside, width=width, low=low, sweep=True)
    # The bottom of the ring is remachined, the external and inner shaft bores are retained.
    mask = (b.Pos(0, -s * 56, 0) * b.Box(126, 66, 80)) - b.Cylinder(53.82, 100)
    arm = arm - mask
    if inside:
        # r55 leaves 2 nominal mm from the actuator. The y=73 shelf stays clear by 1.2.
        pad = skin(prev, inside, -1) & rect(
            -39,
            39,
            min(s * 27, s * 71.8),
            max(s * 27, s * 71.8),
            -inside - 0.05,
            0.1,
            5.0,
        )
        pad = pad - b.Cylinder(55.0, 70.0)
        arm = arm + pad
    return good(arm, key + "_Rev3", "147975")
