# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Neutral STEP interference and H01 connectivity checks. No mating-pair exclusions."""

import argparse
import hashlib
import json
from pathlib import Path

import build123d as b
import numpy as np
from verify import check, keyed


def overlap(a, b):
    common = a.intersect(b)
    return sum(abs(s.volume) for s in common.solids()) if common else 0.0


def inspect(folder):
    src = folder / "model.step"
    names = keyed(folder / "parts.csv")
    assembly = b.import_step(src)
    parts = {s.label: s for s in assembly.children}
    check(
        len(assembly.children) == len(parts) and parts.keys() == names.keys(),
        "Unexpected instance list",
    )
    bodies = list(parts)
    bounds = np.array(
        [[list(x.min), list(x.max)] for x in [o.bounding_box() for o in parts.values()]]
    )
    head = {k for k in names if names[k]["zone"] == "Head"}
    anchor = "C04" if "C04" in parts else "H02_Cervical"
    joins = []
    hits = []
    errors = []
    tested = 0
    vtol = 1.0e-5
    for i, key in enumerate(bodies):
        low, high = bounds[i]
        d = (
            np.minimum(high, bounds[i + 1 :, 1]) - np.maximum(low, bounds[i + 1 :, 0])
        ).min(axis=1)
        for j in np.flatnonzero(d >= -1.0e-5):
            other = bodies[i + 1 + j]
            try:
                if d[j] > 1.0e-5:
                    tested += 1
                    vol = overlap(parts[key], parts[other])
                    check(np.isfinite(vol), "Non-finite Boolean volume")
                    if vol > vtol:
                        hits.append([key, other, vol])
                if key in head | {anchor} and other in head | {anchor}:
                    if parts[key].distance_to(parts[other]) < 1.0e-4:
                        joins.append([key, other])
            except Exception as exc:
                errors.append([key, other, type(exc).__name__])
        if i and not i % 200:
            print("Visited", i, "bodies,", tested, "pairs", flush=True)
    seen = {anchor}
    for _ in range(len(head)):
        for a, c in joins:
            if a in seen or c in seen:
                seen.update((a, c))
    unreachable = sorted(head - seen)
    checks = []
    if head:
        # Radius 7.49 mm on the service axis, through C04 (if present) to the skull.
        gauge = b.Pos(0, 10, (1397 + 1529) / 2) * b.Cylinder(7.49, 1529 - 1397)
        for k in sorted(head | ({anchor} if anchor in parts else set())):
            v = overlap(parts[k], gauge)
            if v > vtol:
                checks.append([k, v])
    with src.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    result = dict(
        sha256=digest,
        bodies=len(parts),
        bbox_candidates=tested,
        bbox_min_overlap_mm=1.0e-5,
        volume_threshold_mm3=vtol,
        interferences=hits,
        boolean_errors=errors,
        head_contact_pairs=joins,
        head_unreachable=unreachable,
        head_gauge_obstructions=checks,
        scope="Neutral nominal solids. Contact is not fastening, preload, swept clearance or safety.",
    )
    (folder / "fit.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(
        len(parts),
        "parts,",
        tested,
        "candidate pairs,",
        len(hits),
        "hits,",
        len(errors),
        "errors.",
    )
    if hits or errors or unreachable or checks:
        raise SystemExit("Inspect fit.json")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    inspect(p.parse_args().folder)
