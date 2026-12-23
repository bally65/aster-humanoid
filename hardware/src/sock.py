# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Reserves for stationary mating plugs and flexible leads. Cable bends represent neutral CAD only."""

import json

import numpy as np
from core import BRONZE, COPPER, cub
from geometry import X, Y, Z, mat, rx
from kin import KDRV, D
from lower import stock


def plugs(m):
    end = {}
    for ref, owner, p, u in m.anchors:
        if ref not in ("HRLN", "HYLN", "KMLP", "ANIN", "ANON", "TM1N"):
            continue
        # Clock the radial connector on the RS03 stator by one bolt pitch without changing output reference.
        if ref == "KMLP":
            u = rx(45.0) @ u
            p = KDRV + rx(45.0) @ (p - KDRV)
            a = X
            q = cub(-6.6, 6.6, -3.0, 3.0, 0.78, 11.75, 0.7, Z)
            h = 11.75
        else:
            a = Y if ref in ["HYLN"] else (X if ref in ["ANIN", "ANON"] else Z)
            q = cub(-6.15, 6.15, -2.1, 2.1, -2.75, 9.05, 0.5, Z)
            h = 9.05
        b0 = np.cross(u, a)
        T = mat(p, np.column_stack((a, b0, u)))
        stock(
            m,
            "LP_" + ref,
            owner,
            q,
            "腿端插頭 " + ref,
            1.3,
            "XT30-GH" if ref == "KMLP" else "XT30-22",
            BRONZE,
            "plug",
            "出線方向待供應商外殼端口確認。",
            T,
        )
        end[ref] = (owner, p + u * h, u)
    return end


def leads(m):
    end = plugs(m)
    from cables import wire

    guided = json.loads((D / "data/harness.json").read_text(encoding="utf-8"))
    for k, (p, r, g) in guided.items():
        opt = end[k][1:] if k in end else None
        wire(
            m,
            "LG_" + k,
            g,
            np.array(p),
            r,
            26.0 if r < 2.6 else 57.0,
            COPPER if k.startswith("bus") else "B06C42",
            k + " 腿部線束",
            trim=0.92 if opt is None else 0.01,
            terminal=opt,
        )
