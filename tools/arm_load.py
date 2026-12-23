# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Pose-dependent gravity and force-closure screen. No real load or motor commands."""

import argparse
import json
import sys
from pathlib import Path

import build123d as b
import numpy as np
from verify import check, keyed, vec

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "hardware" / "src"))
from geometry import Z
from grip import to_local
from opposition import fit, situation
from static_arm import (
    CASES,
    DRIVE_K,
    RET,
    Inverse,
    reserve_masses,
)


def build_screen(folder):
    rows = keyed(folder / "parts.csv")
    check(
        "H01_Cranium" in rows and "PR_01" in rows and len(rows) == 1466,
        "Use the full R2 + H01 assembly",
    )
    data = []
    # Fixed pelvis. Right arm held at neutral, moving together with the trunk.
    for row in rows.values():
        group = row["zone"]
        if group in ("LeftArm", "Body"):
            owner = row["owner"]
        elif group in ("RightArm", "Head", "Computer"):
            owner = "BASE"
        else:
            continue
        data.append(
            dict(
                owner=owner,
                gram=float(row["design_g"]),
                com=vec(row, "cx_mm cy_mm cz_mm"),
            )
        )
    shapes = b.import_step(folder / "model.step").children
    pads = {}
    for s in shapes:
        k = s.label
        if k.startswith("D") and k.endswith("_P") and rows[k]["zone"] == "LeftArm":
            v, f = s.tessellate(0.025, 0.15)
            pads[k] = np.array([list(pt) for pt in v]), f
    check(len(pads) == 14, "Expected 14 left finger pads")
    neutral = to_local(pads)
    grasp = situation(neutral)
    reserve = reserve_masses()
    reserve += [("BASE", g, c * [-1, 1, 1]) for _, g, c in reserve[:7]]
    return Inverse(data, grasp, case=reserve)


def screen(m, mu):
    cases = []
    for name, angles in CASES.items():
        result = m.basic(np.array(angles, dtype=float))
        sol = fit(
            m.contact,
            m.joints,
            [result["unit_load"], Z * 0],
            mu=mu,
            desired=RET,
            fac=12,
        )
        grip = 0.0 if sol is None else sol["kg"] * DRIVE_K
        capacity = min(result["payload_margin"], grip)
        cases.append(
            dict(
                pose=name,
                angles_deg=angles,
                drive_kg=float(result["payload_margin"]),
                grip_kg=float(grip),
                screen_kg=float(capacity),
                limiter="握持" if grip < result["payload_margin"] else result["axis"],
                solver_feasible=sol is not None,
                hand_mm=result["handCG"].round(4).tolist(),
                empty_Nm=result["b"].round(6).tolist(),
                delta_Nm_per_kg=result["kg"].round(6).tolist(),
                wrist_push_N_for_3kg=(result["motor_b"] + 3 * result["motor_kg"])[8:]
                .round(5)
                .tolist(),
            )
        )
    return dict(mu=mu, diameter_mm=20, working_fraction=DRIVE_K, poses=cases)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--mu", nargs="+", type=float, default=[0.35, 0.5, 0.6])
    a = p.parse_args()
    if any(not 0.05 <= x <= 1.5 for x in a.mu):
        p.error("Use a positive coefficient in the screening range.")
    m = build_screen(a.folder)
    trial = [screen(m, mu) for mu in a.mu]
    (a.folder / "arm-load.json").write_text(
        json.dumps(
            dict(
                scope="fixed pelvis · right arm neutral · static only · not a rating",
                cases=trial,
            ),
            ensure_ascii=False,
            indent=2,
            allow_nan=False,
        )
        + "\n",
        encoding="utf-8",
    )
    for t in trial:
        print(
            "mu",
            t["mu"],
            [
                (r["pose"], round(r["screen_kg"], 3), r["limiter"])
                for r in t["poses"][:5]
            ],
        )


if __name__ == "__main__":
    main()
