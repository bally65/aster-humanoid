# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Assembly entry functions and shared output registry."""

from arm import arm
from core import Model
from hand import hand
from shoulder import shoulder
from trunk import body, pelvis
from wrist_joint import powerwrist


def assembly(portion="complete", wire=False, flex=False):
    m = Model()
    if portion in ["complete", "core"]:
        body(m)
    if portion in ["complete", "left", "root"]:
        shoulder(m)
    if portion == "complete":
        for row in m.screws:
            if row["into"] == "TEST_BASE":
                row.update(
                    into="C01L",
                    limit=12,
                    margin=3,
                    notes="穿 58 隔距套與 8mm 肩胛板，鎖左胸椎貫穿牙",
                )
        for i in range(1, 5):
            m.parts["S01_F" + str(i)][0]["notes"] = "鎖左胸椎 C01L M6，剩餘 3 mm"
    if portion in ["complete", "left", "upper"]:
        arm(m)
    if portion in ["complete", "left", "lower"]:
        powerwrist(m)
    if portion in ["complete", "left", "palm"]:
        hand(m, flex=flex)
    if portion in ["pelvis"]:
        pelvis(m)
    if wire:
        from cables import cables

        if portion in ["complete", "left", "core"]:
            cables(m, portion)
        if portion in ["complete", "left", "palm"]:
            from tendon import tendons

            tendons(m)
    return m
