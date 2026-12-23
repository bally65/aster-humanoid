# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Rebuild the neutral fit model and instance tables. No private CAD prerequisites."""

import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "hardware" / "src"))
import build123d as b
import numpy as np
from core import datafunc
from revision import assembly, model


def table(out, fields, rows):
    with out.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(fields.split())
        writer.writerows(rows)


def fl(v):
    return [round(float(x), 6) for x in v]


def inventory(m, out, target):
    rows = []
    groups = Counter()
    for name, (meta, s) in m.parts.items():
        groups[meta["zone"]] += 1
        rgb = "".join(f"{round(x * 255):02x}" for x in list(s.color)[:3])
        rows.append(
            [
                name,
                *[
                    meta[k]
                    for k in (
                        "code",
                        "zone",
                        "owner",
                        "role",
                        "name",
                        "material",
                        "process",
                    )
                ],
                round(meta["gram"], 6),
                *fl(s.center()),
                rgb,
                meta["notes"],
            ]
        )
    table(
        out / "parts.csv",
        "id code zone owner role name material process design_g cx_mm cy_mm cz_mm rgb notes",
        rows,
    )
    table(
        out / "fasteners.csv",
        "id type owner into grip_mm nominal_engagement_mm limit_mm bottom_margin_mm x_mm y_mm z_mm nx ny nz notes",
        [
            [
                d[k]
                for k in (
                    "id",
                    "type",
                    "owner",
                    "into",
                    "grip",
                    "engage",
                    "limit",
                    "margin",
                )
            ]
            + fl(d["seat"])
            + fl(d["head_dir"])
            + [d["notes"]]
            for d in m.screws
        ],
    )
    table(
        out / "routes.csv",
        "id owner name length_mm radius_mm min_bend_estimate_mm",
        [
            [r["id"], r["owner"], r["name"], *fl([r["length"], r["radius"], r["minR"]])]
            for r in m.routes
        ],
    )
    (out / "paths.json").write_text(
        json.dumps(
            {d["id"]: d["path"] for d in m.routes}, default=datafunc, allow_nan=False
        )
        + "\n",
        encoding="utf-8",
    )
    total = sum(float(row[8]) for row in rows)
    com = (
        np.array([row[8] for row in rows])
        @ np.array([row[9:12] for row in rows])
        / total
    )
    info = {
        "model": target,
        "solids": len(rows),
        "zones": dict(groups),
        "fastener_seats": len(m.screws),
        "routes": len(m.routes),
        "modelled_g": round(total, 4),
        "modelled_com_mm": fl(com),
        "external_seats": sorted(set(r["into"] for r in m.screws) - m.parts.keys()),
        "basis": "Nominal CAD and assigned purchased mass only. No simulation reserves.",
    }
    if target == "full" and info["external_seats"]:
        raise ValueError(f"Missing receivers {info['external_seats']}")
    (out / "assembly.json").write_text(
        json.dumps(info, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(info, ensure_ascii=False), flush=True)


def generate(target, folder):
    if not __debug__:
        raise RuntimeError("Keep geometry assertions enabled")
    out = folder / target
    out.mkdir(parents=True, exist_ok=False)
    print("Building", target, "in", out, flush=True)
    m = model(target)
    a = assembly(m, target)
    inventory(m, out, target)
    if not b.export_step(a, out / "model.step", timestamp="2000-01-01T00:00:00"):
        raise RuntimeError("STEP export failed")
    print("Wrote", out / "model.step", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("target", choices=["arm", "foot", "head", "body", "full", "all"])
    p.add_argument(
        "--out",
        type=Path,
        default=ROOT / "build",
        help="A new subdirectory will be created per target.",
    )
    args = p.parse_args()
    for key in (
        ["arm", "foot", "head", "full"] if args.target == "all" else [args.target]
    ):
        generate(key, args.out)


if __name__ == "__main__":
    main()
