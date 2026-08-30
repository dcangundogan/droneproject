#!/usr/bin/env python3
"""Fixture tests for the P3 small-N divergence forecast.

The forecast decides whether the schedule is spent on the large cells at all,
so its arithmetic is pinned by hand-calculated cases rather than by whatever
the implementation happens to produce.
"""

from __future__ import annotations

import csv
import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
FORECAST = TOOLS / "p3_divergence_forecast.py"

RAW_FIELDS = (
    "schema_version", "drones", "seed", "scenario", "horizon_seconds",
    "position_rms", "position_rms_bound", "position_rms_ratio",
    "position_max", "position_max_bound", "position_max_ratio",
    "velocity_max", "target_max", "attitude_max", "motor_max", "battery_max",
    "telemetry_centre_max", "telemetry_speed_max", "telemetry_composed_max",
    "armed_mismatches", "crashed_mismatches", "lifecycle_mismatches",
    "telemetry_count_mismatches", "pair_margin", "sdf_margin",
    "crash_pair_within_margin", "obstacle_sdf_within_margin",
    "warning_pair_within_margin", "separation_exact_within_margin",
    "crash_ambiguity_latched", "cpu_wall_seconds", "cuda_wall_seconds",
    "outcome",
)

HORIZONS = (0.02, 0.10, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0)
EPSILON = 1e-9


def rms_bound(horizon: float) -> float:
    return min(0.050, 0.001 + 0.0008 * horizon)


def max_bound(horizon: float) -> float:
    return min(0.050, 2.0 * rms_bound(horizon))


def write_raw(path: Path, drones: int, errors: dict, *, outcome: str = "pass",
              ambiguous: bool = False, horizons=HORIZONS,
              schema: str = "p3-parity-v1") -> None:
    """`errors` maps horizon -> (position_rms, position_max)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=RAW_FIELDS)
        writer.writeheader()
        for horizon in horizons:
            rms, maximum = errors.get(horizon, (0.0, 0.0))
            row = {name: 0 for name in RAW_FIELDS}
            row.update({
                "schema_version": schema,
                "drones": drones,
                "seed": 42,
                "scenario": "patrol",
                "horizon_seconds": repr(horizon),
                "position_rms": repr(rms),
                "position_rms_bound": repr(rms_bound(horizon)),
                "position_max": repr(maximum),
                "position_max_bound": repr(max_bound(horizon)),
                "crash_pair_within_margin": 1 if ambiguous else 0,
                "outcome": "threshold_ambiguous" if ambiguous else outcome,
            })
            writer.writerow(row)
    meta = path.with_suffix(path.suffix + ".metadata.json")
    meta.write_text(json.dumps({
        "schema": "p3-parity-metadata-v1",
        "raw_csv_schema": "p3-parity-v1",
        "drones": drones,
        "horizon_seconds": 60.0,
        "seed": 42,
        "scenario": "patrol",
        "outcome": "threshold_ambiguous" if ambiguous else outcome,
        "crash_ambiguity_latched": bool(ambiguous),
    }, indent=2), encoding="utf-8")


def run_forecast(root: Path, out: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(FORECAST),
         "--small", str(root / "n-25" / "parity.csv"),
         "--small", str(root / "n-100" / "parity.csv"),
         "--out", str(out)],
        capture_output=True, text=True, check=False)


def read_forecast_csv(out: Path) -> dict:
    with (out.with_suffix(".csv")).open(encoding="utf-8") as handle:
        return {row["metric"] + "@" + row["target_drones"]: row
                for row in csv.DictReader(handle)}


class ForecastArithmetic(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.raw = self.dir / "raw"
        self.out = self.dir / "forecast.md"

    def test_all_zero_errors_are_not_estimable(self) -> None:
        # With no checkpoint where both cells measured something, the exponent
        # would only measure the epsilon guard. The record says so rather than
        # substituting a value that could read as a pass.
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        for key in ("position_rms@2000", "position_max@10000"):
            self.assertEqual(rows[key]["verdict"], "not_estimable")
            self.assertEqual(rows[key]["exponent"], "")
            self.assertEqual(rows[key]["forecast"], "")
        self.assertIn("not_estimable", self.out.read_text(encoding="utf-8"))
        # The summary must never describe an unprojected forecast as a pass.
        summary = result.stdout.lower()
        self.assertIn("not estimable", summary)
        self.assertNotIn("all within", summary)

    def test_a_zero_reference_cell_is_not_estimable_even_with_signal(self) -> None:
        # N=100 diverges but N=25 is bit-identical: this is exactly the epsilon
        # artefact that produced a 1.99e5 m forecast on the real data.
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (1e-6, 5e-6) for h in HORIZONS})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        self.assertEqual(rows["position_rms@2000"]["verdict"], "not_estimable")

    def test_only_informative_checkpoints_set_the_exponent(self) -> None:
        # H=30 would give the largest ratio but N=25 measured zero there, so it
        # carries no information and must not drive the exponent.
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {10.0: (3e-9, 7e-9), 2.0: (3e-9, 7e-9)})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {10.0: (15e-9, 31e-9), 2.0: (15e-9, 31e-9),
                   30.0: (1e-3, 1e-3)})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        self.assertAlmostEqual(
            float(rows["position_rms@2000"]["exponent"]), 1.0, places=5)
        self.assertEqual(rows["position_rms@2000"]["verdict"], "within")

    def test_decreasing_error_clamps_the_exponent_at_zero(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {h: (1e-5, 2e-5) for h in HORIZONS})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (1e-7, 2e-7) for h in HORIZONS})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        # A shrinking error would give a negative exponent; the clamp keeps the
        # forecast from promising improvement with scale.
        self.assertAlmostEqual(float(rows["position_rms@2000"]["exponent"]), 0.0)
        self.assertAlmostEqual(
            float(rows["position_rms@2000"]["forecast"]), 1e-7 + EPSILON,
            places=15)

    def test_equal_errors_forecast_the_measured_value(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {h: (3e-6, 6e-6) for h in HORIZONS})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (3e-6, 6e-6) for h in HORIZONS})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        self.assertAlmostEqual(float(rows["position_max@10000"]["exponent"]), 0.0)
        self.assertAlmostEqual(
            float(rows["position_max@10000"]["forecast"]), 6e-6 + EPSILON,
            places=15)

    def test_quadrupling_error_gives_exponent_one(self) -> None:
        # error_100 = 4 * error_25 over a 4x agent ratio, so q = 1 exactly.
        # Chosen so the ratio is 4 *after* epsilon is added: epsilon is 1e-9,
        # so 3e-9 -> 4e-9 and 15e-9 -> 16e-9.
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {h: (3e-9, 7e-9) for h in HORIZONS})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (15e-9, 31e-9) for h in HORIZONS})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        self.assertAlmostEqual(
            float(rows["position_rms@2000"]["exponent"]), 1.0, places=5)
        # forecast(2000) = (4e-6 + eps) * (2000/100)^q. The exponent comes from
        # a log/exp round trip, so compare relatively rather than to an
        # absolute decimal place.
        expected_rms = (15e-9 + EPSILON) * 20.0
        self.assertAlmostEqual(
            float(rows["position_rms@2000"]["forecast"]), expected_rms,
            delta=expected_rms * 1e-5)
        # forecast(10000) uses the H=2 checkpoint and a 100x ratio.
        expected_max = (31e-9 + EPSILON) * 100.0
        self.assertAlmostEqual(
            float(rows["position_max@10000"]["forecast"]), expected_max,
            delta=expected_max * 1e-5)

    def test_each_target_reads_its_own_checkpoint(self) -> None:
        # Only H=10 and H=2 carry signal; a tool reading the wrong checkpoint
        # would forecast zero for one of the two targets.
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {h: (1e-6, 1e-6) for h in HORIZONS} |
                  {10.0: (1e-6, 1e-6), 2.0: (5e-7, 5e-7)})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (2e-6, 2e-6) for h in HORIZONS} |
                  {10.0: (4e-6, 4e-6), 2.0: (2e-6, 2e-6)})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        self.assertAlmostEqual(
            float(rows["position_rms@2000"]["source_horizon"]), 10.0)
        self.assertAlmostEqual(
            float(rows["position_rms@10000"]["source_horizon"]), 2.0)
        self.assertGreater(float(rows["position_rms@2000"]["forecast"]), 0.0)
        self.assertGreater(float(rows["position_rms@10000"]["forecast"]), 0.0)

    def test_forecast_equal_to_the_bound_is_allowed(self) -> None:
        # The gates are inclusive, so a forecast landing exactly on the bound
        # is a pass rather than a NO-GO.
        target = max_bound(10.0)
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {10.0: (1e-9, target - EPSILON)})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {10.0: (1e-9, target - EPSILON)})
        result = run_forecast(self.raw, self.out)
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = read_forecast_csv(self.out)
        row = rows["position_max@2000"]
        self.assertAlmostEqual(float(row["forecast"]), target, places=15)
        self.assertAlmostEqual(float(row["bound"]), target, places=15)
        self.assertEqual(row["verdict"], "within")

    def test_forecast_above_the_bound_is_a_no_go(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {h: (1e-3, 1e-3) for h in HORIZONS})
        write_raw(self.raw / "n-100" / "parity.csv", 100,
                  {h: (8e-3, 8e-3) for h in HORIZONS})
        result = run_forecast(self.raw, self.out)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("exceeds", (result.stdout + result.stderr).lower())


class ForecastRejection(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.raw = self.dir / "raw"
        self.out = self.dir / "forecast.md"

    def _expect_failure(self, fragment: str) -> None:
        result = run_forecast(self.raw, self.out)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(fragment, (result.stdout + result.stderr).lower())
        self.assertFalse(self.out.exists())

    def test_rejects_a_non_pass_small_cell(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {}, outcome="fail")
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        self._expect_failure("outcome")

    def test_rejects_threshold_ambiguity(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {}, ambiguous=True)
        self._expect_failure("ambigu")

    def test_rejects_an_unknown_schema(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {}, schema="p3-parity-v2")
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        self._expect_failure("schema")

    def test_rejects_a_missing_checkpoint(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {},
                  horizons=(0.02, 0.10, 1.0, 5.0, 10.0, 30.0, 60.0))
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        self._expect_failure("checkpoint")

    def test_rejects_a_duplicate_checkpoint(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {},
                  horizons=HORIZONS + (60.0,))
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        self._expect_failure("duplicate")

    def test_rejects_an_unexpected_drone_count(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 250, {})
        self._expect_failure("drone")

    def test_rejects_a_nonfinite_measurement(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25,
                  {10.0: (float("nan"), 0.0)})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        self._expect_failure("finite")

    def test_rejects_an_unknown_column(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        path = self.raw / "n-25" / "parity.csv"
        text = path.read_text(encoding="utf-8").splitlines()
        text[0] = text[0] + ",surprise"
        path.write_text("\n".join(text) + "\n", encoding="utf-8")
        self._expect_failure("column")

    def test_does_not_mutate_raw_inputs(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        before = {
            path: path.read_bytes()
            for path in sorted(self.raw.rglob("*")) if path.is_file()}
        run_forecast(self.raw, self.out)
        after = {
            path: path.read_bytes()
            for path in sorted(self.raw.rglob("*")) if path.is_file()}
        self.assertEqual(before, after)

    def test_rejects_writing_over_a_raw_input(self) -> None:
        write_raw(self.raw / "n-25" / "parity.csv", 25, {})
        write_raw(self.raw / "n-100" / "parity.csv", 100, {})
        result = subprocess.run(
            [sys.executable, str(FORECAST),
             "--small", str(self.raw / "n-25" / "parity.csv"),
             "--small", str(self.raw / "n-100" / "parity.csv"),
             "--out", str(self.raw / "n-25" / "parity.csv")],
            capture_output=True, text=True, check=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("output", (result.stdout + result.stderr).lower())


if __name__ == "__main__":
    unittest.main(verbosity=2)
