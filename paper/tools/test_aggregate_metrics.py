import csv
import hashlib
import json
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


if __name__ == "__main__":
    unittest.main()
