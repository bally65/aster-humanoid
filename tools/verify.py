# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Cross-check the exported tables and BRep. Strict defaults for the original revision."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import build123d as b
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / "hardware" / "data" / "reference.csv"
COUNTS = {
    "arm": (360, 126, 37),
    "foot": (47, 26, 0),
    "head": (14, 8, 0),
    "body": (1452, 633, 102),
    "full": (1466, 641, 102),
}
EXTERNAL = {
    "arm": {"TEST_BASE"},
    "foot": {"F35"},
    "head": {"C04"},
    "body": set(),
    "full": set(),
}


def check(cond, issue):
    if not cond:
        raise ValueError(issue)


def keyed(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    d = {r["id"]: r for r in rows}
    check("" not in d and len(d) == len(rows), f"Duplicate/empty ID in {path.name}")
    return d


def vec(row, cols):
    a = np.array([float(row[k]) for k in cols.split()])
    check(np.isfinite(a).all(), f"Invalid number {row['id']}")
    return a


def audit_tables(folder, kind):
    parts, seats, routes = [
        keyed(folder / (k + ".csv")) for k in ("parts", "fasteners", "routes")
    ]
    info = json.loads((folder / "assembly.json").read_text(encoding="utf-8"))
    check(
        (len(parts), len(seats), len(routes)) == COUNTS[kind], "Unexpected table counts"
    )
    check(
        (info["solids"], info["fastener_seats"], info["routes"]) == COUNTS[kind],
        "Stale manifest",
    )
    check(
        {s["into"] for s in seats.values()} - set(parts) == EXTERNAL[kind],
        "Missing or unexpected external seat",
    )
    unknown = []
    max_offset = 0.0
    for k, s in seats.items():
        check(
            k in parts and s["owner"] == parts[k]["owner"],
            f"Invalid fastener owner {k}",
        )
        check(s["into"] != k, f"Self receiver {k}")
        axis = vec(s, "nx ny nz")
        check(abs(np.linalg.norm(axis) - 1) < 2e-6, f"Fastener direction {k}")
        off = np.linalg.norm(
            np.cross(
                vec(parts[k], "cx_mm cy_mm cz_mm") - vec(s, "x_mm y_mm z_mm"), axis
            )
        )
        check(off < 0.005, f"Seat off the fastener axis {k} by {off:.4f} mm")
        max_offset = max(max_offset, off)
        g, e = vec(s, "grip_mm nominal_engagement_mm")
        check(g >= 0 and e > 0, f"Invalid nominal grip or engagement {k}")
        if not s["limit_mm"] and not s["bottom_margin_mm"]:
            unknown.append(k)
        else:
            lim, gap = vec(s, "limit_mm bottom_margin_mm")
            check(abs(lim - e - gap) < 1.0e-5 and gap >= -1.0e-5, f"Nominal depth {k}")
    check(
        set(unknown) == {k for k in parts if k.startswith(("H05_M3x", "H06_M3x"))},
        "Unexpected unclassified thread limit",
    )
    paths = json.loads((folder / "paths.json").read_text(encoding="utf-8"))
    check(
        routes.keys()
        == paths.keys()
        == {k for k, v in parts.items() if v["role"] == "cable"},
        "Missing path or cable ID",
    )
    bends = {}
    for k, r in routes.items():
        check(parts[k]["owner"] == r["owner"], f"Invalid route owner {k}")
        p = np.asarray(paths[k], dtype=float)
        check(
            p.ndim == 2 and p.shape[1] == 3 and len(p) > 1 and np.isfinite(p).all(),
            f"Route points {k}",
        )
        length, radius, minimum = vec(r, "length_mm radius_mm min_bend_estimate_mm")
        check(min(length, radius, minimum) > 0, f"Bad route data {k}")
        check(
            np.linalg.norm(p[-1] - p[0]) <= length + 0.1,
            f"Route shorter than endpoint distance {k}",
        )
        bends[k] = minimum / (2 * radius)
    mass = np.array([float(r["design_g"]) for r in parts.values()])
    check(
        np.all(mass >= 0) and abs(mass.sum() - info["modelled_g"]) < 0.001,
        "Mass total mismatch",
    )
    return parts, dict(
        fastener_axis_offset_max_mm=float(max_offset),
        external_receivers=sorted(EXTERNAL[kind]),
        unverified_thread_limits=unknown,
        smallest_bend_radius_over_nominal_diameter=sorted(
            bends.items(), key=lambda x: x[1]
        )[:6],
    )


def verify(folder, reference=True, quick=False):
    info = json.loads((folder / "assembly.json").read_text(encoding="utf-8"))
    kind = info["model"]
    parts, result = audit_tables(folder, kind)
    result.update(
        model=kind,
        counts=COUNTS[kind],
        checked_brep=not quick,
        reference_comparison=False,
    )
    if quick:
        return result
    path = folder / "model.step"
    with path.open("rb") as f:
        result["sha256"] = hashlib.file_digest(f, "sha256").hexdigest()
    assy = b.import_step(path)
    by = {s.label: s for s in assy.children}
    check(
        len(assy.children) == len(assy.solids()) == len(by)
        and by.keys() == parts.keys(),
        "STEP names, solids or table IDs do not match",
    )
    use_ref = reference and kind in ("full", "body", "foot", "head")
    ref = keyed(BASELINE) if use_ref else {}
    if use_ref:
        check(by.keys() <= ref.keys(), "Unexpected ID relative to baseline")
    maxima = {"bounds_mm": 0.0, "center_mm": 0.0, "volume_mm3": 0.0}
    worst = {}
    lo = []
    hi = []
    for k, o in by.items():
        check(o.is_valid and len(o.solids()) == 1 and o.volume > 0, f"Invalid BRep {k}")
        bb = o.bounding_box()
        lo.append(list(bb.min))
        hi.append(list(bb.max))
        center = np.array(list(o.center()))
        check(
            np.linalg.norm(center - vec(parts[k], "cx_mm cy_mm cz_mm")) < 0.01,
            f"Inconsistent table center {k}",
        )
        if use_ref:
            r = ref[k]
            metrics = {
                "bounds_mm": np.max(
                    abs(np.r_[lo[-1], hi[-1]] - vec(r, "x0 y0 z0 x1 y1 z1"))
                ),
                "center_mm": np.linalg.norm(center - vec(r, "cx cy cz")),
                "volume_mm3": abs(o.volume - float(r["volume_mm3"])),
            }
            for field, x in metrics.items():
                if x > maxima[field]:
                    maxima[field] = float(x)
                    worst[field] = k
            check(
                metrics["bounds_mm"] < 0.005
                and metrics["center_mm"] < 0.005
                and metrics["volume_mm3"] < max(0.002, 0.00001 * o.volume),
                f"Unexpected source geometry change {k}: {metrics}",
            )
    result["bounds_mm"] = [np.min(lo, axis=0).tolist(), np.max(hi, axis=0).tolist()]
    if use_ref:
        result.update(
            reference_comparison=True, reference_maximum=maxima, worst_id=worst
        )
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--tables-only", action="store_true")
    ap.add_argument(
        "--changed-design",
        action="store_true",
        help="Skip external geometry reference. Table and STEP consistency still required.",
    )
    args = ap.parse_args()
    result = verify(args.folder, not args.changed_design, args.tables_only)
    text = json.dumps(result, indent=2, allow_nan=False)
    name = "table-check.json" if args.tables_only else "verification.json"
    (args.folder / name).write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
