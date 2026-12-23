#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Screen design assumptions with the Python standard library. No device IO."""

import argparse
import json
import math
from decimal import Decimal, ROUND_CEILING
from pathlib import Path

EXAMPLE = Path(__file__).resolve().parents[1] / "references" / "example.json"


def scalar(x, field, low=0.0, high=1.0e10):
    if type(x) not in (int, float) or not math.isfinite(x) or not low <= x <= high:
        raise ValueError(f"{field}: value must be a finite number in [{low}, {high}]")
    return x


def items(conf, key):
    rows = conf[key]
    if not isinstance(rows, list) or not rows:
        raise ValueError(f"{key}: supply a nonempty list")
    seen = set()
    for row in rows:
        name = row["id"]
        if not isinstance(name, str) or not name.strip() or name in seen:
            raise ValueError(f"{key}: blank or duplicate id")
        seen.add(name)
        yield row


def screen(conf):
    mass = scalar(conf["payload_kg"], "payload_kg", 0, 1000)
    margin = scalar(conf["reserve_fraction"], "reserve_fraction", 0, 1)
    hole = scalar(conf["hole_error_mm"], "hole_error_mm")
    angle = scalar(conf["axis_error_deg"], "axis_error_deg", 0, 180)
    tip = scalar(conf["tip_target_mm"], "tip_target_mm", 1.0e-9)
    poses = []
    for p in items(conf, "poses"):
        r = scalar(p["radius_to_axis_mm"], "radius_to_axis_mm", 1.0e-6)
        h = scalar(p["gravity_arm_mm"], "gravity_arm_mm", 0, r)
        payload_nm = mass * 9.80665 * h / 1000
        tip_mm = 2 * r * math.sin(math.radians(angle) / 2)
        max_error = math.degrees(2 * math.asin(min(1, tip / (2 * r))))
        poses.append(
            dict(
                id=p["id"],
                payload_only_Nm=round(payload_nm, 6),
                one_axis_chord_mm=round(tip_mm, 6),
                one_axis_budget_deg=round(max_error, 7),
                one_axis_within_tip_target=tip_mm <= tip,
            )
        )
    costs = []
    for row in items(conf, "costs"):
        base = Decimal(str(scalar(row["subtotal_twd"], "subtotal_twd")))
        cap = Decimal(str(scalar(row["cap_twd"], "cap_twd", 1)))
        missing = row["unpriced"]
        if not isinstance(missing, list) or not all(
            isinstance(k, str) and k.strip() for k in missing
        ):
            raise ValueError("unpriced must be a list of item names")
        total = (base * (1 + Decimal(str(margin)))).to_integral_value(
            rounding=ROUND_CEILING
        )
        flag = "over" if total > cap else "incomplete" if missing else "within_estimate"
        costs.append(
            dict(
                id=row["id"],
                with_reserve_twd=int(total),
                remaining_twd=float(cap - total),
                unpriced=missing,
                status=flag,
            )
        )
    return dict(
        scope="screen only · no load rating, tolerance acceptance or purchase approval",
        payload_kg=mass,
        two_opposing_hole_errors_mm=round(2 * hole, 8),
        poses=poses,
        costs=costs,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("file", type=Path, nargs="?", default=EXAMPLE)
    p.add_argument("--out", type=Path)
    p.add_argument(
        "--strict",
        action="store_true",
        help="Exit 2 for budget flags or one-axis mismatch.",
    )
    a = p.parse_args()
    try:
        data = screen(json.loads(a.file.read_text(encoding="utf-8")))
        text = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
        if a.out:
            with a.out.open("x", encoding="utf-8") as f:
                f.write(text + "\n")
        print(text)
    except (KeyError, ValueError, TypeError, OverflowError, OSError) as e:
        p.error(str(e))
    if a.strict and (
        any(x["status"] != "within_estimate" for x in data["costs"])
        or not all(x["one_axis_within_tip_target"] for x in data["poses"])
    ):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
