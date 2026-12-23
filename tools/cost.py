# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Recompute legacy estimates and keep R2 replacements separate from unquoted work."""

import argparse
import csv
import json
from decimal import ROUND_CEILING
from decimal import Decimal as Q
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "hardware" / "data"


def number(value, positive=False):
    x = Q(value)
    if not x.is_finite() or x < 0 or (positive and not x > 0):
        raise ValueError(f"Unexpected cost or quantity {value}")
    return x


def read(file, key):
    with file.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    d = {x[key]: x for x in rows}
    if len(d) != len(rows) or not rows or "" in d:
        raise ValueError(f"Empty or duplicate row ID in {file.name}")
    return d


def estimate(base, changes, factor=Q("1.1")):
    values = {}
    scope = {}
    missing = {"arm": [], "body": []}
    for key, r in base.items():
        values[key] = (
            number(r["quantity"], True)
            * number(r["unit"])
            * number(r["fx_to_twd"], True)
        ).quantize(Q(".01"))
        scope[key] = "arm" if r["group"] in ("台架", "左臂") else "body"

    def report(items, excluded):
        result = {}
        for name, allowed, cap in [
            ("arm_and_fixture", {"arm"}, 100000),
            ("whole_including_arm_and_fixture", {"arm", "body"}, 300000),
        ]:
            cost = sum((v for k, v in items.items() if scope[k] in allowed), Q(0))
            total = int((cost * factor).to_integral_value(rounding=ROUND_CEILING))
            left = sorted(key for g in allowed for key in excluded.get(g, []))
            result[name] = dict(
                subtotal_twd=float(cost),
                with_reserve_twd=total,
                cap_twd=cap,
                balance_before_unpriced_twd=cap - total,
                unpriced_ids=left,
                status="over"
                if total > cap
                else "incomplete"
                if left
                else "within_estimate",
            )
        return result

    original = report(values, {})
    remain = values.copy()
    for k, r in changes.items():
        scope[k] = r["scope"]
        if scope[k] not in missing or k in values:
            raise ValueError(f"Bad scope or ID {k}")
        number(r["quantity"], True)
        old = r["replace_row"]
        if old:
            if old not in remain or old not in base or scope[old] != scope[k]:
                raise ValueError(
                    f"Unknown, duplicated or cross-budget replacement {old}"
                )
            del remain[old]
        if not r["total_twd"].strip():
            missing[scope[k]].append(k)
        else:
            if not r["source_date"].strip():
                raise ValueError(f"Provide a basis and date for {k}")
            remain[k] = number(r["total_twd"])
    return {
        "basis": "Historical B03 planning costs; estimates, not quotes. TWD. Includes a fixture.",
        "factor": float(factor),
        "baseline_rows": len(base),
        "legacy_B03": original,
        "R2_H01_known_lines_only": report(remain, missing),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--baseline", type=Path, default=DATA / "budget-b03.csv")
    p.add_argument("--changes", type=Path, default=DATA / "budget-changes.csv")
    p.add_argument("--reserve", default="0.10")
    args = p.parse_args()
    base = read(args.baseline, "row")
    changes = read(args.changes, "id")
    if set(base) != set(read(DATA / "budget-b03.csv", "row")) or set(changes) != set(
        read(DATA / "budget-changes.csv", "id")
    ):
        raise ValueError("Incomplete worksheet or unexpected IDs for this revision")
    data = estimate(base, changes, 1 + number(args.reserve))
    print(json.dumps(data, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
