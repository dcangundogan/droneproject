import csv
import hashlib
import math
import statistics
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import aggregate_metrics


HEADER = [
    "schema_version", "run_id", "seed", "backend", "neighbor_search",
    "drone_count", "scenario", "sample_time", "state_time", "active_count",
    "total_count", "center_x", "center_y", "center_z", "swarm_radius",
    "average_altitude", "average_speed", "minimum_separation",
    "minimum_separation_status", "average_formation_error",
    "separation_warning_pairs", "cumulative_crashes",
    "cumulative_conservative_contacts", "total_path_length",
    "mean_path_length", "scenario_step", "scenario_step_count",
    "completion_status", "completion_time", "deadlock",
]


def terminal_row(run_id: str, seed: int, mean_path: float) -> dict[str, str]:
    row = {name: "0" for name in HEADER}
    row.update({
        "schema_version": "p2-v1",
        "run_id": run_id,
        "seed": str(seed),
        "backend": "cpu",
        "neighbor_search": "grid",
        "drone_count": "3",
        "scenario": "none",
        "sample_time": "10",
        "state_time": "10",
        "minimum_separation_status": "exact",
        "completion_status": "looping",
        "completion_time": "unavailable",
        "mean_path_length": str(mean_path),
        "total_path_length": str(mean_path * 3),
    })
    return row


class AggregateMetricsTests(unittest.TestCase):
    def write_success(
        self, root: Path, run_id: str, seed: int, mean_path: float,
        terminal_updates=None,
    ):
        metrics = root / f"{run_id}.csv"
        manifest = root / f"{run_id}.json"
        terminal = terminal_row(run_id, seed, mean_path)
        if terminal_updates is not None:
            terminal.update(terminal_updates)
        with metrics.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=HEADER)
            writer.writeheader()
            writer.writerow(terminal)
        manifest.write_text(json.dumps({
            "schema": "p2-metadata-v1",
            "run_id": run_id,
            "run_status": "success",
            "raw_csv_schema": "p2-v1",
            "raw_csv_path": str(metrics),
            "row_count": 1,
            "dropped_count": 0,
            "final_simulated_time": 10,
            "configuration": {
                "backend": "cpu",
                "drone_count": 3,
                "scenario": "none",
                "seed": str(seed),
                "neighbor_search": "grid",
            },
        }), encoding="utf-8")
        return metrics, manifest

    def test_aggregates_terminal_metrics_and_retains_failures(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            first = self.write_success(root, "run-a", 42, 1.0)
            second = self.write_success(root, "run-b", 43, 3.0)
            index = root / "index.csv"
            fields = [
                "run_id", "backend", "drone_count", "scenario", "seed",
                "neighbor_search", "process_exit_code", "status", "metrics_path",
                "manifest_path", "stdout_path", "stderr_path",
            ]
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                for run_id, seed, paths in (("run-a", 42, first), ("run-b", 43, second)):
                    writer.writerow({
                        "run_id": run_id, "backend": "cpu", "drone_count": 3,
                        "scenario": "none", "seed": seed, "neighbor_search": "grid",
                        "process_exit_code": 0, "status": "success",
                        "metrics_path": paths[0], "manifest_path": paths[1],
                        "stdout_path": root / f"{run_id}.out",
                        "stderr_path": root / f"{run_id}.err",
                    })
                writer.writerow({
                    "run_id": "run-failed", "backend": "cpu", "drone_count": 3,
                    "scenario": "none", "seed": 44, "neighbor_search": "grid",
                    "process_exit_code": 2, "status": "failed",
                    "metrics_path": root / "missing.csv",
                    "manifest_path": root / "missing.json",
                    "stdout_path": root / "failed.out", "stderr_path": root / "failed.err",
                })

            before = {
                path: hashlib.sha256(path.read_bytes()).hexdigest()
                for path in (first[0], second[0])
            }
            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            after = {
                path: hashlib.sha256(path.read_bytes()).hexdigest()
                for path in (first[0], second[0])
            }
            self.assertEqual(before, after)

            with output.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            failed = [row for row in rows if row["run_id"] == "run-failed"]
            self.assertEqual(failed[0]["status"], "failed")
            grouped = [
                row for row in rows
                if row["record_type"] == "group" and row["metric"] == "mean_path_length"
            ]
            self.assertEqual(grouped[0]["group_count"], "2")
            self.assertEqual(float(grouped[0]["group_mean"]), 2.0)
            self.assertAlmostEqual(float(grouped[0]["group_stddev"]), 2 ** 0.5)
            self.assertAlmostEqual(float(grouped[0]["group_ci95"]), 1.96)

    def test_rejects_a_malformed_raw_schema(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            metrics, manifest = self.write_success(root, "bad", 42, 1.0)
            incomplete_header = [name for name in HEADER if name != "center_y"]
            with metrics.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=incomplete_header)
                writer.writeheader()
                writer.writerow({
                    key: value for key, value in terminal_row("bad", 42, 1.0).items()
                    if key in incomplete_header
                })
            index = root / "index.csv"
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=[
                    "run_id", "backend", "drone_count", "scenario", "seed",
                    "neighbor_search", "process_exit_code", "status", "metrics_path",
                    "manifest_path", "stdout_path", "stderr_path",
                ])
                writer.writeheader()
                writer.writerow({
                    "run_id": "bad", "backend": "cpu", "drone_count": 3,
                    "scenario": "none", "seed": 42, "neighbor_search": "grid",
                    "process_exit_code": 0, "status": "success",
                    "metrics_path": metrics, "manifest_path": manifest,
                    "stdout_path": root / "out", "stderr_path": root / "err",
                })
            with self.assertRaises(ValueError):
                aggregate_metrics.aggregate(index, root / "aggregate.csv")

    def test_rejects_a_raw_row_with_the_wrong_width(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            metrics, manifest = self.write_success(root, "bad-width", 42, 1.0)
            lines = metrics.read_text(encoding="utf-8").splitlines()
            metrics.write_text(
                f"{lines[0]}\n{lines[1]},unexpected\n", encoding="utf-8")
            index = root / "index.csv"
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=[
                    "run_id", "backend", "drone_count", "scenario", "seed",
                    "neighbor_search", "process_exit_code", "status", "metrics_path",
                    "manifest_path", "stdout_path", "stderr_path",
                ])
                writer.writeheader()
                writer.writerow({
                    "run_id": "bad-width", "backend": "cpu", "drone_count": 3,
                    "scenario": "none", "seed": 42, "neighbor_search": "grid",
                    "process_exit_code": 0, "status": "success",
                    "metrics_path": metrics, "manifest_path": manifest,
                    "stdout_path": root / "out", "stderr_path": root / "err",
                })
            with self.assertRaisesRegex(ValueError, "row width"):
                aggregate_metrics.aggregate(index, root / "aggregate.csv")

    def test_preserves_terminal_status_and_groups_only_exact_separation(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            exact = self.write_success(
                root, "exact", 42, 1.0,
                {"minimum_separation": "0.5", "minimum_separation_status": "exact",
                 "completion_status": "completed", "completion_time": "8.0"},
            )
            limited = self.write_success(
                root, "limited", 43, 1.0,
                {"minimum_separation": "0.25", "minimum_separation_status": "limited",
                 "completion_status": "unfinished", "completion_time": "unavailable"},
            )
            index = root / "index.csv"
            fields = [
                "run_id", "backend", "drone_count", "scenario", "seed",
                "neighbor_search", "process_exit_code", "status", "metrics_path",
                "manifest_path", "stdout_path", "stderr_path",
            ]
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                for run_id, seed, paths in (("exact", 42, exact), ("limited", 43, limited)):
                    writer.writerow({
                        "run_id": run_id, "backend": "cpu", "drone_count": 3,
                        "scenario": "none", "seed": seed, "neighbor_search": "grid",
                        "process_exit_code": 0, "status": "success",
                        "metrics_path": paths[0], "manifest_path": paths[1],
                        "stdout_path": root / f"{run_id}.out",
                        "stderr_path": root / f"{run_id}.err",
                    })

            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            with output.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))

            exact_minimum = next(
                row for row in rows
                if row["run_id"] == "exact" and row["metric"] == "minimum_separation"
            )
            limited_minimum = next(
                row for row in rows
                if row["run_id"] == "limited" and row["metric"] == "minimum_separation"
            )
            self.assertEqual(exact_minimum["status"], "exact")
            self.assertEqual(limited_minimum["status"], "limited")
            minimum_group = next(
                row for row in rows
                if row["record_type"] == "group" and row["metric"] == "minimum_separation"
            )
            self.assertEqual(minimum_group["group_count"], "1")

            exact_completion = next(
                row for row in rows
                if row["run_id"] == "exact" and row["metric"] == "completion_time"
            )
            unfinished_completion = next(
                row for row in rows
                if row["run_id"] == "limited" and row["metric"] == "completion_time"
            )
            self.assertEqual(exact_completion["status"], "completed")
            self.assertEqual(unfinished_completion["status"], "unfinished")

    def test_rejects_output_alias_without_modifying_raw_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            metrics, manifest = self.write_success(root, "run-a", 42, 1.0)
            index = root / "index.csv"
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=[
                    "run_id", "backend", "drone_count", "scenario", "seed",
                    "neighbor_search", "process_exit_code", "status", "metrics_path",
                    "manifest_path", "stdout_path", "stderr_path",
                ])
                writer.writeheader()
                writer.writerow({
                    "run_id": "run-a", "backend": "cpu", "drone_count": 3,
                    "scenario": "none", "seed": 42, "neighbor_search": "grid",
                    "process_exit_code": 0, "status": "success",
                    "metrics_path": metrics, "manifest_path": manifest,
                    "stdout_path": root / "run-a.out", "stderr_path": root / "run-a.err",
                })
            before = hashlib.sha256(metrics.read_bytes()).hexdigest()
            with self.assertRaisesRegex(ValueError, "output path aliases"):
                aggregate_metrics.aggregate(index, metrics)
            self.assertEqual(hashlib.sha256(metrics.read_bytes()).hexdigest(), before)

    def test_rejects_identity_mismatch_across_index_manifest_and_raw(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            metrics, manifest = self.write_success(root, "raw-run", 42, 1.0)
            index = root / "index.csv"
            with index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=[
                    "run_id", "backend", "drone_count", "scenario", "seed",
                    "neighbor_search", "process_exit_code", "status", "metrics_path",
                    "manifest_path", "stdout_path", "stderr_path",
                ])
                writer.writeheader()
                writer.writerow({
                    "run_id": "index-run", "backend": "cpu", "drone_count": 3,
                    "scenario": "none", "seed": 42, "neighbor_search": "grid",
                    "process_exit_code": 0, "status": "success",
                    "metrics_path": metrics, "manifest_path": manifest,
                    "stdout_path": root / "run.out", "stderr_path": root / "run.err",
                })
            with self.assertRaisesRegex(ValueError, "identity mismatch"):
                aggregate_metrics.aggregate(index, root / "aggregate.csv")


# Two-sided 95% Student-t critical values from published tables. These pin the
# quantile against an independent source rather than against whatever this
# implementation happens to produce.
PUBLISHED_T_975 = {
    1: 12.7062047362,
    2: 4.30265272991,
    3: 3.18244630528,
    4: 2.77644510520,
    9: 2.26215716280,
    29: 2.04522964213,
    100: 1.98397151845,
}


class StudentTInterval(unittest.TestCase):
    def test_quantile_matches_published_tables(self):
        for degrees, expected in PUBLISHED_T_975.items():
            with self.subTest(degrees_of_freedom=degrees):
                self.assertAlmostEqual(
                    aggregate_metrics.student_t_quantile_975(degrees),
                    expected, places=8)

    def test_quantile_rejects_zero_degrees_of_freedom(self):
        with self.assertRaises(ValueError):
            aggregate_metrics.student_t_quantile_975(0)

    def test_regularised_incomplete_beta_matches_hand_values(self):
        # I_x(a, b) at points with closed forms: the arcsine case is symmetric
        # at x = 1/2, and I_x(1, 1) is the identity.
        self.assertAlmostEqual(
            aggregate_metrics.regularised_incomplete_beta(0.5, 0.5, 0.5),
            0.5, places=12)
        self.assertAlmostEqual(
            aggregate_metrics.regularised_incomplete_beta(1.0, 1.0, 0.25),
            0.25, places=12)
        # I_x(a, b) = 1 - I_{1-x}(b, a).
        self.assertAlmostEqual(
            aggregate_metrics.regularised_incomplete_beta(2.0, 5.0, 0.3),
            1.0 - aggregate_metrics.regularised_incomplete_beta(5.0, 2.0, 0.7),
            places=12)
        self.assertEqual(
            aggregate_metrics.regularised_incomplete_beta(2.0, 3.0, 0.0), 0.0)
        self.assertEqual(
            aggregate_metrics.regularised_incomplete_beta(2.0, 3.0, 1.0), 1.0)

    def test_half_width_matches_a_hand_calculation(self):
        # x = [1, 2, 3, 4]: mean 2.5, s = sqrt(5/3) = 1.2909944487358056,
        # t(0.975, 3) = 3.18244630528, so the half-width is
        # 3.18244630528 * 1.2909944487358056 / sqrt(4).
        self.assertAlmostEqual(
            aggregate_metrics.student_t_half_width([1.0, 2.0, 3.0, 4.0]),
            2.054260256760879, places=9)

    def test_half_width_is_unavailable_for_one_sample(self):
        self.assertEqual(
            aggregate_metrics.student_t_half_width([1.0]), "unavailable")

    def test_half_width_is_wider_than_the_normal_approximation(self):
        # The t interval is strictly wider at every finite sample size; that is
        # why the campaign reports it rather than 1.96 * s / sqrt(n).
        values = [1.0, 2.0, 3.0, 4.0, 6.0]
        normal = 1.96 * statistics.stdev(values) / math.sqrt(len(values))
        self.assertGreater(
            aggregate_metrics.student_t_half_width(values), normal)


class P4Axes(unittest.TestCase):
    def index_fields(self):
        return [
            "run_id", "backend", "drone_count", "scenario", "seed",
            "neighbor_search", "process_exit_code", "status", "metrics_path",
            "manifest_path", "stdout_path", "stderr_path", "controller",
            "formation_spacing",
        ]

    def write_index(self, root, rows, fields=None):
        index = root / "index.csv"
        with index.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=fields or self.index_fields())
            writer.writeheader()
            writer.writerows(rows)
        return index

    def run_row(self, root, helper, run_id, seed, mean_path, **extra):
        paths = helper(root, run_id, seed, mean_path)
        row = {
            "run_id": run_id, "backend": "cpu", "drone_count": 3,
            "scenario": "none", "seed": seed, "neighbor_search": "grid",
            "process_exit_code": 0, "status": "success",
            "metrics_path": paths[0], "manifest_path": paths[1],
            "stdout_path": root / (run_id + ".out"),
            "stderr_path": root / (run_id + ".err"),
            "controller": "apf-full", "formation_spacing": "automatic",
        }
        row.update(extra)
        return row

    def group_rows(self, output, metric="mean_path_length"):
        with output.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        return [
            row for row in rows
            if row["record_type"] == "group" and row["metric"] == metric
        ]

    def test_controller_separates_groups(self):
        # Two runs identical except for the controller must never pool: doing
        # so would average an ablation together with its own baseline.
        helper = AggregateMetricsTests().write_success
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            index = self.write_index(root, [
                self.run_row(root, helper, "run-a", 1001, 1.0),
                self.run_row(root, helper, "run-b", 1001, 3.0,
                             controller="apf-naive"),
            ])
            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            groups = self.group_rows(output)
            self.assertEqual(
                set(row["controller"] for row in groups),
                {"apf-full", "apf-naive"})
            for row in groups:
                self.assertEqual(row["group_count"], "1")

    def test_formation_spacing_separates_groups(self):
        helper = AggregateMetricsTests().write_success
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            index = self.write_index(root, [
                self.run_row(root, helper, "run-a", 1001, 1.0),
                self.run_row(root, helper, "run-b", 1001, 3.0,
                             formation_spacing="6"),
            ])
            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            groups = self.group_rows(output)
            self.assertEqual(
                set(row["formation_spacing"] for row in groups),
                {"automatic", "6"})

    def test_same_axes_still_pool_and_carry_both_intervals(self):
        helper = AggregateMetricsTests().write_success
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            index = self.write_index(root, [
                self.run_row(root, helper, "run-a", 1001, 1.0),
                self.run_row(root, helper, "run-b", 1002, 3.0),
            ])
            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            groups = self.group_rows(output)
            self.assertEqual(len(groups), 1)
            self.assertEqual(groups[0]["group_count"], "2")
            # The normal approximation keeps its recorded definition, and the
            # t interval is reported beside it. With n = 2 the t half-width is
            # t(0.975, 1) * s / sqrt(2) and s = sqrt(2).
            self.assertAlmostEqual(float(groups[0]["group_ci95"]), 1.96)
            self.assertAlmostEqual(
                float(groups[0]["group_ci95_t"]),
                PUBLISHED_T_975[1], places=6)

    def test_index_without_the_p4_axes_reads_the_shipped_levels(self):
        # P2 indexes predate both axes. They must aggregate as the single
        # shipped level rather than being rejected.
        helper = AggregateMetricsTests().write_success
        legacy_fields = self.index_fields()[:-2]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = []
            for run_id, seed, mean_path in (
                ("run-a", 1001, 1.0), ("run-b", 1002, 3.0)
            ):
                row = self.run_row(root, helper, run_id, seed, mean_path)
                del row["controller"]
                del row["formation_spacing"]
                rows.append(row)
            index = self.write_index(root, rows, fields=legacy_fields)
            output = root / "aggregate.csv"
            aggregate_metrics.aggregate(index, output)
            groups = self.group_rows(output)
            self.assertEqual(len(groups), 1)
            self.assertEqual(groups[0]["controller"], "apf-full")
            self.assertEqual(groups[0]["formation_spacing"], "automatic")
            self.assertEqual(groups[0]["group_count"], "2")


class RecordedP2Evidence(unittest.TestCase):
    def test_recorded_p2_sample_still_reproduces(self):
        # docs/evidence/p2-sample/aggregate.csv is recorded evidence. Adding
        # the P4 axes and the t interval must not move a single value it
        # already contains.
        repository = Path(__file__).resolve().parents[2]
        sample = repository / "docs" / "evidence" / "p2-sample"
        index = sample / "index.csv"
        recorded = sample / "aggregate.csv"
        if not index.exists() or not recorded.exists():
            self.skipTest("recorded P2 sample is not present")
        with recorded.open(newline="", encoding="utf-8") as stream:
            expected = list(csv.DictReader(stream))
        # The recorded index and every metadata sidecar store absolute paths
        # into the worktree they were produced in, which no longer exists, so
        # the sample cannot be re-aggregated in place on any other machine.
        # The whole sample is copied to a temporary tree and both the index and
        # the sidecars are rebased there, which leaves the recorded evidence
        # untouched while still proving that no recorded value moves.
        with tempfile.TemporaryDirectory() as directory:
            relocated = Path(directory) / "p2-sample"
            shutil.copytree(sample, relocated)
            rebased_index = relocated / "index.csv"
            with rebased_index.open(newline="", encoding="utf-8") as stream:
                reader = csv.DictReader(stream)
                index_fields = list(reader.fieldnames)
                index_rows = list(reader)
            for row in index_rows:
                for field in ("metrics_path", "manifest_path",
                              "stdout_path", "stderr_path"):
                    parts = row[field].replace("\\", "/").split("/")
                    row[field] = str(relocated / parts[-2] / parts[-1])
                manifest = Path(row["manifest_path"])
                payload = json.loads(manifest.read_text(encoding="utf-8"))
                payload["raw_csv_path"] = row["metrics_path"]
                manifest.write_text(json.dumps(payload), encoding="utf-8")
            with rebased_index.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=index_fields)
                writer.writeheader()
                writer.writerows(index_rows)
            output = Path(directory) / "aggregate.csv"
            aggregate_metrics.aggregate(rebased_index, output)
            with output.open(newline="", encoding="utf-8") as stream:
                actual = list(csv.DictReader(stream))
        self.assertEqual(len(actual), len(expected))
        for expected_row, actual_row in zip(expected, actual):
            for field, value in expected_row.items():
                message = "recorded P2 field " + field + " changed"
                # Numeric fields are compared as numbers rather than as text.
                # statistics.stdev differs in its last unit in the last place
                # between interpreter versions, so the recorded decimal string
                # is not reproducible across Pythons even when the value is
                # unchanged. A real change in the aggregator moves values by
                # far more than one ULP.
                try:
                    expected_value = float(value)
                    actual_value = float(actual_row[field])
                except ValueError:
                    self.assertEqual(actual_row[field], value, message)
                    continue
                self.assertAlmostEqual(
                    actual_value, expected_value,
                    delta=max(abs(expected_value), 1.0) * 1.0e-12,
                    msg=message)


if __name__ == "__main__":
    unittest.main()
