# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Mated-plug routing allowances. These are maximal insert/eject design spaces, not connector tooling."""

import numpy as np
from core import cub, orient
from geometry import WF, F, G, X, Z, mat, rz
from shoulder import J2, J3
from trunk import YM


def plugs(m):
    d = {}
    for k, grp, p, u in m.anchors:
        # Only one connector used per two-port joint; branched external harness.
        if k in ["T1N", "J2N", "J3N"]:
            continue
        if k in ["J2P", "J3P", "J5N", "T1P"]:
            T = {"J2P": J2 @ mat(a=rz(-90)), "J3P": J3, "J5N": WF, "T1P": YM}[k]
            a = T[:3, 1]
            c = np.cross(u, a)
            mat0 = mat(p, np.column_stack((a, c, u)))
            q = cub(-6.15, 6.15, -2.1, 2.1, -2.75, 9.05, 0.5, Z)
            typ = "XT30-22"
            end = p + u * 9.05
            wt = 1.1
        elif k == "J1P":
            a = X
            c = np.cross(u, a)
            mat0 = mat(p, np.column_stack((a, c, u)))
            q = cub(-3.1, 3.1, -15.1, 15.1, -4.15, 15.6, 1.2, Z)
            typ = "XT30-GH"
            end = p + 15.6 * u
            wt = 2.2
        elif k in ["J4P", "J6AP", "J6BP"]:
            # leads are integral; no molded housing at the root
            d[k] = [grp, p, u]
            continue
        elif k.startswith("M"):
            a = -G[:, 2] if k == "M0P" else G[:, 1]
            c = np.cross(u, a)
            mat0 = mat(p, np.column_stack((a, c, u)))
            q = cub(-3.7, 3.7, -1.55, 1.55, 0.12, 4.8, 0.38, Z)
            typ = "SH6"
            end = p + 4.8 * u
            wt = 0.28
        elif k == "J7P":
            a = F[:, 0]
            c = np.cross(u, a)
            mat0 = mat(p, np.column_stack((a, c, u)))
            q = cub(-4.2, 4.2, -2.55, 2.55, -2.0, 6.4, 0.72, Z)
            typ = "BUS3"
            end = p + 6.4 * u
            wt = 0.73
        else:
            # XT30UW and GH pair keep-out behind the end cover
            mat0 = mat(p + 0.77 * u, orient(u))
            q = cub(-6.6, 6.6, -3.0, 3.0, 0.0, 11.0, 0.9, Z)
            typ = "XT30-GH"
            end = p + 11.77 * u
            wt = 1.85
        m.add(
            ("CX_" if k[0] in "PT" else "WX_") + k,
            grp,
            mat0,
            q,
            typ + " 插頭配合空間",
            "BUY",
            "D49445",
            wt,
            typ,
            "外購",
            "方向依馬達安裝鐘位。接點、熱縮與尾套需用配線樣品複核",
            "plug",
        )
        d[k] = [grp, end, u]
    return d
