# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Proofs of wiring between exported tables, mechanics and limits, including deliberate failures."""

import csv
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / "skills" / "aster-humanoid"
sys.path[0:0] = [
    str(x)
    for x in (
        ROOT / "tools",
        ROOT / "hardware" / "src",
        SKILL / "scripts",
        ROOT / "sim",
    )
]
import closure
import cost
import foot_parts
import kin
import run
import screen
import verify
import wrist_math


class Screening(unittest.TestCase):
    def setUp(self):
        self.e = json.loads(screen.EXAMPLE.read_text(encoding="utf-8"))

    def test_example(self):
        d = screen.screen(self.e)
        self.assertEqual(d["two_opposing_hole_errors_mm"], 0.2)
        self.assertAlmostEqual(d["poses"][1]["payload_only_Nm"], 16.180972, places=5)
        self.assertAlmostEqual(d["poses"][1]["one_axis_chord_mm"], 0.994838, places=5)
        self.assertFalse(d["poses"][1]["one_axis_within_tip_target"])
        self.assertEqual([x["status"] for x in d["costs"]], ["incomplete", "over"])

    def test_bad_inputs(self):
        for x in [math.inf, -1, True, "3", math.nan]:
            with self.assertRaises(ValueError):
                screen.screen(dict(self.e, payload_kg=x))
        with self.assertRaises(ValueError):
            screen.screen(dict(self.e, poses=self.e["poses"] * 2))
        self.e["poses"][0]["gravity_arm_mm"] = 400
        with self.assertRaises(ValueError):
            screen.screen(self.e)

    def test_cost_and_replacements(self):
        base = cost.read(cost.DATA / "budget-b03.csv", "row")
        changes = cost.read(cost.DATA / "budget-changes.csv", "id")
        d = cost.estimate(base, changes)
        self.assertEqual(
            d, json.loads((ROOT / "checks/cost.json").read_text(encoding="utf-8"))
        )
        self.assertEqual(d["legacy_B03"]["arm_and_fixture"]["with_reserve_twd"], 98536)
        r = d["R2_H01_known_lines_only"]
        self.assertEqual(r["arm_and_fixture"]["status"], "incomplete")
        self.assertEqual(r["whole_including_arm_and_fixture"]["status"], "over")
        changes["R10"]["total_twd"] = "200"
        with self.assertRaises(ValueError):
            cost.estimate(base, changes)
        changes["R10"]["source_date"] = "illustrative test"
        changes["R10"]["replace_row"] = changes["R01"]["replace_row"]
        with self.assertRaises(ValueError):
            cost.estimate(base, changes)


class Mechanism(unittest.TestCase):
    def test_newton_inputs(self):
        for k in run.CASES:
            _, ref, _ = run.reference(k)
            self.assertEqual(ref["root_input_max"], 0)
            self.assertEqual(ref["joints"], 31)

    def test_toe_revision_and_rotation(self):
        self.assertEqual(kin.P2_TOE[-1], 102.25)
        for a in [-3.0, 0.0, 5.0, 10.0, 14.0]:
            front, rear, phase = foot_parts.pin_locations(a)
            x, y, m, g, _ = kin.toe(a)
            np.testing.assert_allclose([x[1:], y[1:]], [front, rear], atol=1e-9)
            self.assertAlmostEqual(m, phase, places=8)
            grad = (kin.toe(a + 1.0e-4)[2] - kin.toe(a - 1.0e-4)[2]) / 2.0e-4
            self.assertAlmostEqual(grad, g, places=6)
        with self.assertRaises(ValueError):
            foot_parts.pin_locations(0, L=1.0)

    def test_wrist_jacobian_by_difference(self):
        for a in [(0.0, 0.0), (25.0, 10.0), (-20.0, -10.0)]:
            r = np.array(a)
            _, u, _, jac = wrist_math.remote(*a)
            eps = 1.0e-5
            f = lambda q: wrist_math.remote(*q)[1][:, 2]
            approx = np.column_stack(
                [(f(r + d) - f(r - d)) / (2 * eps) for d in np.eye(2) * np.rad2deg(eps)]
            )
            np.testing.assert_allclose(approx, jac, atol=1e-6)
            axial, rod, j = wrist_math.projectload(a, [1.1, 0.25])
            np.testing.assert_allclose(j.T @ axial / 1000, [1.1, 0.25], atol=1.0e-9)

    def test_corrupted_pin_fails_closure(self):
        samples = np.zeros((3, 38))
        samples[1:, 13] = np.deg2rad([5, 10])
        samples[1:, 20] = np.deg2rad([8, 4])
        a, b = kin.toe(0)[:2]
        p = np.array([[a, b], [a, b]])
        self.assertTrue(closure.study(samples, p)["within_numeric_tolerance"])
        p[1, 1, 1] += 1.0
        self.assertFalse(closure.study(samples, p)["within_numeric_tolerance"])

    def test_table_cross_checks_and_failure(self):
        source = ROOT / "checks" / "full"
        parts, info = verify.audit_tables(source, "full")
        self.assertEqual(len(parts), 1466)
        self.assertEqual(len(info["unverified_thread_limits"]), 8)
        self.assertLess(info["fastener_axis_offset_max_mm"], 0.005)
        with tempfile.TemporaryDirectory() as name:
            temp = Path(name)
            for file in [
                "parts.csv",
                "fasteners.csv",
                "routes.csv",
                "paths.json",
                "assembly.json",
            ]:
                shutil.copyfile(source / file, temp / file)
            p = temp / "fasteners.csv"
            with p.open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            pin = next(x for x in rows if x["id"] == "M13F")
            pin["z_mm"] = float(pin["z_mm"]) + 2.0
            with p.open("w", encoding="utf-8", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            with self.assertRaisesRegex(ValueError, "M13F"):
                verify.audit_tables(temp, "full")


if __name__ == "__main__":
    unittest.main()
