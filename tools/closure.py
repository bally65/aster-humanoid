# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Check P2 toe-pin and ankle-rod closure at solver outputs and angle midpoints.

This reconstructs CAD linkage frames from the seven joint angles of each leg.
It cannot measure real pin gaps or validate a different playback interpolator.
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "hardware" / "src"))
import kin as k
from geometry import at


def pins(folder):
    with (folder / "fasteners.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = {r["id"]: r for r in csv.DictReader(f)}
    center = []
    for prefix in ("", "X_"):
        points = []
        for i, tag in enumerate(("M13F", "M13H")):
            r = rows[prefix + tag]
            if r["into"] != prefix + ("M16P", "M11P")[i]:
                raise ValueError(f"Incorrect pin receiver {tag}")
            # Compare pin centrelines in the section x=65, independent of shoulder length.
            pts = np.array([65.0, float(r["y_mm"]), float(r["z_mm"])])
            points.append(pts)
        center.append(points)
    return np.array(center)


def study(q, measured):
    if q.ndim != 2 or q.shape[1] != 38 or not np.isfinite(q).all() or not len(q):
        raise ValueError("Expected finite Newton R2 joint samples")
    zero = k.calcankle(0.0, 0.0)
    a0, b0 = k.toe(0.0)[:2]
    maxima = {
        x: 0.0
        for x in (
            "front_pin_mm",
            "rear_pin_mm",
            "ankle_upper_mm",
            "ankle_lower_mm",
            "rod_length_mm",
            "coupler_length_mm",
        )
    }

    def error(key, r):
        norm = float(np.linalg.norm(r))
        if not np.isfinite(norm):
            raise ValueError(key)
        maxima[key] = max(maxima[key], norm)

    for side, begin in enumerate([7, 14]):
        array = np.rad2deg(q[:, begin : begin + 7])
        samples = np.empty((2 * len(array) - 1, 7))
        samples[::2] = array
        samples[1::2] = (array[:-1] + array[1:]) * 0.5
        # Express the reflected side in the same local leg frame, matching kin.mirrorpose.
        for angles in samples:
            t = k.frames(angles)
            front = at(t["Toe"], measured[side, 0])
            rear = at(t["TM"], measured[side, 1])
            error("front_pin_mm", front - at(t["TL"], a0))
            error("rear_pin_mm", rear - at(t["TL"], b0))
            error("coupler_length_mm", np.linalg.norm(front - rear) - k.P2_TOE[-1])
            for tag, (upper, lower, *_) in zip("IO", zero):
                u = at(t["B" + tag], upper)
                p = at(t["Ft"], lower)
                error("ankle_upper_mm", u - at(t["D" + tag], upper))
                error("ankle_lower_mm", p - at(t["D" + tag], lower))
                error("rod_length_mm", np.linalg.norm(u - p) - k.LINK)
    return dict(
        samples=len(q),
        midpoints=len(q) - 1,
        legs=2,
        maxima=maxima,
        within_numeric_tolerance=max(maxima.values()) < 0.005,
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("assembly", type=Path)
    ap.add_argument("runs", type=Path, help="Directory written by sim/run.py")
    args = ap.parse_args()
    measured = pins(args.assembly)
    files = sorted(args.runs.glob("*/forward_*.npz"))
    if not files:
        raise SystemExit("No simulated runs found")
    report = {}
    for f in files:
        with np.load(f, allow_pickle=False) as a:
            z = study(a["q"], measured)
        report[f.stem] = z
        print(f.stem, z, flush=True)
    (args.runs / "closure.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    if not all(
        z["within_numeric_tolerance"] and z["samples"] == 3001 for z in report.values()
    ):
        raise SystemExit("Incomplete run or a geometric closure check failed.")


if __name__ == "__main__":
    main()
