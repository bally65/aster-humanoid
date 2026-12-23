# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
import math

import numpy as np
from cables import wire
from digits import DIG, LENS, MOTOR, base
from geometry import WG, Z, at, unit, v


def tendon_paths():
    P = {}
    for i in range(5):
        tr = base(i)
        m0 = MOTOR[i]
        L = np.array(LENS[i])
        q = np.cumsum(np.r_[0, L])
        e = np.linalg.inv(WG) @ tr
        if i:
            # winding exit and quarter-circle into a smooth eyelet at the deck
            m = v(*m0, -73.0)
            guide = at(e, [-4.5, 0, 9.15])
            unitz = e[:3, 2]
            proj = guide + unitz * (m[2] - guide[2]) / unitz[2]
            d = proj - m
            d[2] = 0.0
            a = unit(d)
            l = np.linalg.norm(d)
            # choose tangent giving maximum free passage in plan
            ray = a * 2.99 / l + np.cross(a, Z) * math.sqrt(1 - (2.99 / l) ** 2)
            start = m + ray * 2.99
            move = unit(proj - start)
            pp = [start, proj - move * 3.05, proj, proj - unitz * 3.05]
        else:
            start = v(-6.50, -25.15, -40.0)
            pp = [start, (-6.46, -25.15, -42.2), at(e, [-4.5, 0, 10.35])]
        points = [at(WG, x) for x in pp] + [at(tr, [-4.5, 0, -q[-1] + 0.35])]
        P["K" + str(i) + "T"] = np.array(points)
        # local independent return elements on dorsal side. Breaks denote crimp/wedge lands.
        for j in range(len(L)):
            zstart = 8.2 if j == 0 else -0.5 * (q[j - 1] + q[j]) - 0.2
            zend = -0.5 * (q[j] + q[j + 1]) + 0.2 if j < len(L) - 1 else -q[-1] + 0.35
            P[f"K{i}R{j}"] = at(tr, [[4.5, 0, zstart], [4.5, 0, zend]])
    return P


def tendons(H):
    for k, p in tendon_paths().items():
        act = k.endswith("T")
        i = int(k[1])
        name = DIG[i] + ("指屈曲索" if act else f"指第{int(k[-1]) + 1}節背側回彈段")
        wire(
            H,
            k,
            "H" if act else "D" + k[1] + k[3],
            p,
            0.275 if act else 0.52,
            0.28 if act else 0.96,
            "A95B28" if act else "254856",
            name,
            wirecode="PE055" if act else "TPU104",
        )
