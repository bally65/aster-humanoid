# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Replay original, empty-hand R2 references on a free base. No hardware IO."""

import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CASES = {
    "flat": "flatp_robust_r2",
    "toe5": "rise5p_robust_r2_s2",
    "toe10": "rise10p_robust_r2_s2",
}


def reference(key):
    tag = CASES[key]
    ref = json.loads((HERE / "reference" / f"{tag}.json").read_text(encoding="utf-8"))
    files = [HERE / "inputs" / f"body_{tag}.xml", HERE / "inputs" / f"free_{tag}.npz"]
    for path, kind in zip(files, ["xml", "plan"]):
        if hashlib.sha256(path.read_bytes()).hexdigest() != ref[kind + "_sha256"]:
            raise ValueError(
                f"Input changed: {path.name}. Use a fresh reference label for a new design."
            )
    with np.load(files[1], allow_pickle=False) as d:
        if (
            d["q"].shape != (3001, 38)
            or d["v"].shape != (3001, 37)
            or len(d["names"]) != 32
        ):
            raise ValueError("Expected 31 joints and a free root")
        if not np.allclose(np.diff(d["t"]), 0.002) or not all(
            np.isfinite(v).all() for v in d.values() if v.dtype.kind == "f"
        ):
            raise ValueError("Corrupt reference tape")
    return tag, ref, files


def run(key, device, directory):
    from solver import trial

    tag, ref, files = reference(key)
    out = directory / key
    out.mkdir(parents=True, exist_ok=False)
    for f in files:
        shutil.copyfile(f, out / f.name)
    cfg = {
        k: ref[k]
        for k in (
            "mu",
            "ke",
            "kd",
            "kf",
            "toe_rows",
            "toe_k",
            "toe_d",
            "cop_g",
            "cop_d",
            "split",
            "step_mm",
        )
    }
    cfg.update(sub=ref["substeps"], delt=ref["initial_offset"])
    z = trial(out, device, tag, **cfg)
    path = out / ("forward_" + tag + ".npz")
    with np.load(path, allow_pickle=False) as d:
        toe = np.rad2deg(np.max(np.abs(d["q"][:, [13, 20]]), axis=0))
        finite = all(np.isfinite(x).all() for x in d.values())
    metrics = (
        "max_root_position_mm",
        "foot_excursion_mm",
        "saturated",
        "rpm_max",
        "error_deg",
    )
    report = {
        "case": key,
        "variant": "R2, design allowances, no explicit H01 or load",
        "completed": bool(
            finite
            and z["controls"] == 3001
            and not z["reason"]
            and z["root_input_max"] == 0
            and z["resets"] == 0
        ),
        "max_abs_toe_deg_left_right": toe.tolist(),
        "local": {k: z[k] for k in metrics},
        "archived_cuda": {k: ref[k] for k in metrics},
        "exit_reason": z["reason"],
    }
    (out / "comparison.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, indent=2))
    return report["completed"]


def main():
    if not __debug__:
        raise SystemExit("Do not disable solver assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=[*CASES, "all", "verify"])
    parser.add_argument("--device", default="cpu", choices=["cpu", "cuda:0"])
    parser.add_argument("--out", type=Path, default=HERE.parent / "build" / "newton")
    args = parser.parse_args()
    if args.case == "verify":
        for k in CASES:
            _, ref, _ = reference(k)
            print(
                k, ref["controls"], "samples · input hashes match the archived CUDA run"
            )
        return
    results = [
        run(k, args.device, args.out)
        for k in (CASES if args.case == "all" else [args.case])
    ]
    if not all(results):
        raise SystemExit("At least one case did not complete. Inspect comparison.json")


if __name__ == "__main__":
    main()
