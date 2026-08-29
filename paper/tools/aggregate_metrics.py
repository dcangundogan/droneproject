#!/usr/bin/env python3
"""Validate P2 experiment outputs and create a separate long-form aggregate."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import tempfile
from collections import defaultdict
from pathlib import Path


RAW_SCHEMA = "p2-v1"
METADATA_SCHEMA = "p2-metadata-v1"
RAW_FIELDS = (
    "schema_version", "run_id", "seed", "backend", "neighbor_search",
    "drone_count", "scenario", "sample_time", "state_time", "active_count",
    "total_count", "center_x", "center_y", "center_z", "swarm_radius",
    "average_altitude", "average_speed", "minimum_separation",
    "minimum_separation_status", "average_formation_error",
    "separation_warning_pairs", "cumulative_crashes",
    "cumulative_conservative_contacts", "total_path_length",
    "mean_path_length", "scenario_step", "scenario_step_count",
    "completion_status", "completion_time", "deadlock",
)
TERMINAL_METRICS = (
    "active_count",
    "total_count",
    "swarm_radius",
    "average_altitude",
    "average_speed",
    "minimum_separation",
    "average_formation_error",
    "separation_warning_pairs",
    "cumulative_crashes",
    "cumulative_conservative_contacts",
    "total_path_length",
    "mean_path_length",
    "scenario_step",
    "scenario_step_count",
    "completion_time",
    "deadlock",
)
OUTPUT_FIELDS = (
    "record_type",
    "run_id",
    "backend",
    "drone_count",
    "scenario",
    "seed",
    "neighbor_search",
    "metric",
    "status",
    "value",
    "group_count",
    "group_mean",
    "group_stddev",
    "group_ci95",
)
INDEX_FIELDS = {
    "run_id",
    "backend",
    "drone_count",
    "scenario",
    "seed",
    "neighbor_search",
    "process_exit_code",
    "status",
    "metrics_path",
    "manifest_path",
    "stdout_path",
    "stderr_path",
}


def _path_from(index: Path, value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else index.parent / path


def _canonical(path: Path) -> str:
    return os.path.normcase(str(path.resolve()))


def _reject_output_aliases(
    index: Path, output: Path, index_rows: list[dict[str, str]],
) -> None:
    protected = {_canonical(index)}
    for row in index_rows:
        for field in ("metrics_path", "manifest_path", "stdout_path", "stderr_path"):
            protected.add(_canonical(_path_from(index, row[field])))
    if _canonical(output) in protected:
        raise ValueError("output path aliases an input artifact")


def _successful_terminal(index: Path, row: dict[str, str]) -> dict[str, str]:
    manifest_path = _path_from(index, row["manifest_path"])
    metrics_path = _path_from(index, row["metrics_path"])
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError(f"invalid manifest for {row['run_id']}: {error}") from error
    if manifest.get("schema") != METADATA_SCHEMA:
        raise ValueError(f"invalid metadata schema for {row['run_id']}")
    if manifest.get("run_status") != "success":
        raise ValueError(f"successful index cell has failed manifest: {row['run_id']}")
    if manifest.get("raw_csv_schema") != RAW_SCHEMA:
        raise ValueError(f"invalid manifest raw schema for {row['run_id']}")
    configuration = manifest.get("configuration")
    if not isinstance(configuration, dict):
        raise ValueError(f"missing manifest configuration for {row['run_id']}")
    expected = {
        "run_id": row["run_id"],
        "backend": row["backend"],
        "drone_count": row["drone_count"],
        "scenario": row["scenario"],
        "seed": row["seed"],
        "neighbor_search": row["neighbor_search"],
    }
    manifest_identity = {
        "run_id": str(manifest.get("run_id", "")),
        "backend": str(configuration.get("backend", "")),
        "drone_count": str(configuration.get("drone_count", "")),
        "scenario": str(configuration.get("scenario", "")),
        "seed": str(configuration.get("seed", "")),
        "neighbor_search": str(configuration.get("neighbor_search", "")),
    }
    if manifest_identity != expected:
        raise ValueError(f"identity mismatch between index and manifest for {row['run_id']}")
    raw_path = Path(str(manifest.get("raw_csv_path", "")))
    if not raw_path.is_absolute():
        raw_path = manifest_path.parent / raw_path
    if _canonical(raw_path) != _canonical(metrics_path):
        raise ValueError(f"manifest raw path mismatch for {row['run_id']}")
    if manifest.get("dropped_count") != 0:
        raise ValueError(f"successful manifest reports drops for {row['run_id']}")

    try:
        with metrics_path.open(newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames != list(RAW_FIELDS):
                raise ValueError(f"invalid raw header for {row['run_id']}")
            terminal = None
            row_count = 0
            for terminal in reader:
                row_count += 1
                if None in terminal or any(value is None for value in terminal.values()):
                    raise ValueError(f"invalid raw row width for {row['run_id']}")
                if terminal.get("schema_version") != RAW_SCHEMA:
                    raise ValueError(f"invalid raw row schema for {row['run_id']}")
                raw_identity = {
                    key: terminal.get(key, "") for key in expected
                }
                if raw_identity != expected:
                    raise ValueError(
                        f"identity mismatch between index and raw CSV for {row['run_id']}"
                    )
            if terminal is None:
                raise ValueError(f"raw CSV has no rows for {row['run_id']}")
            if manifest.get("row_count") != row_count:
                raise ValueError(f"manifest row count mismatch for {row['run_id']}")
            try:
                final_time = float(manifest.get("final_simulated_time"))
                sample_time = float(terminal["sample_time"])
                state_time = float(terminal["state_time"])
            except (TypeError, ValueError) as error:
                raise ValueError(f"invalid final time for {row['run_id']}") from error
            if not (math.isfinite(final_time) and final_time == sample_time == state_time):
                raise ValueError(f"terminal time mismatch for {row['run_id']}")
            return terminal
    except OSError as error:
        raise ValueError(f"cannot read raw CSV for {row['run_id']}: {error}") from error


def aggregate(index_path: Path | str, output_path: Path | str) -> None:
    index = Path(index_path)
    output = Path(output_path)
    with index.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or not INDEX_FIELDS.issubset(reader.fieldnames):
            raise ValueError("batch index has an invalid schema")
        index_rows = list(reader)
    _reject_output_aliases(index, output, index_rows)

    output_rows: list[dict[str, object]] = []
    groups: dict[tuple[str, str, str, str, str], list[float]] = defaultdict(list)
    for index_row in index_rows:
        base = {
            "record_type": "run",
            "run_id": index_row["run_id"],
            "backend": index_row["backend"],
            "drone_count": index_row["drone_count"],
            "scenario": index_row["scenario"],
            "seed": index_row["seed"],
            "neighbor_search": index_row["neighbor_search"],
            "group_count": "",
            "group_mean": "",
            "group_stddev": "",
            "group_ci95": "",
        }
        if index_row["status"] != "success" or index_row["process_exit_code"] != "0":
            output_rows.append({
                **base, "metric": "", "status": index_row["status"], "value": ""
            })
            continue

        terminal = _successful_terminal(index, index_row)
        for metric in TERMINAL_METRICS:
            raw_value = terminal[metric]
            metric_status = "success"
            include_in_group = True
            if metric == "minimum_separation":
                metric_status = terminal["minimum_separation_status"]
                if metric_status not in {"exact", "limited", "unavailable"}:
                    raise ValueError(
                        f"invalid minimum separation status for {index_row['run_id']}"
                    )
                include_in_group = metric_status == "exact"
            elif metric == "completion_time":
                metric_status = terminal["completion_status"]
                if metric_status not in {"completed", "unfinished", "looping"}:
                    raise ValueError(
                        f"invalid completion status for {index_row['run_id']}"
                    )
                include_in_group = metric_status == "completed"
            if raw_value == "unavailable" or raw_value == "":
                unavailable_status = (
                    metric_status if metric == "completion_time" else "unavailable"
                )
                output_rows.append({
                    **base, "metric": metric, "status": unavailable_status, "value": "",
                })
                continue
            try:
                value = float(raw_value)
            except ValueError as error:
                raise ValueError(
                    f"non-numeric terminal metric {metric} for {index_row['run_id']}"
                ) from error
            if not math.isfinite(value):
                raise ValueError(
                    f"non-finite terminal metric {metric} for {index_row['run_id']}"
                )
            output_rows.append({
                **base, "metric": metric, "status": metric_status, "value": raw_value
            })
            if not include_in_group:
                continue
            key = (
                index_row["backend"], index_row["drone_count"],
                index_row["scenario"], index_row["neighbor_search"], metric,
            )
            groups[key].append(value)

    for (backend, count, scenario, search, metric), values in sorted(groups.items()):
        sample_count = len(values)
        mean = statistics.fmean(values)
        if sample_count >= 2:
            stddev: float | str = statistics.stdev(values)
            ci95: float | str = 1.96 * stddev / math.sqrt(sample_count)
        else:
            stddev = "unavailable"
            ci95 = "unavailable"
        output_rows.append({
            "record_type": "group",
            "run_id": "",
            "backend": backend,
            "drone_count": count,
            "scenario": scenario,
            "seed": "",
            "neighbor_search": search,
            "metric": metric,
            "status": "success",
            "value": "",
            "group_count": sample_count,
            "group_mean": repr(mean),
            "group_stddev": repr(stddev) if isinstance(stddev, float) else stddev,
            "group_ci95": repr(ci95) if isinstance(ci95, float) else ci95,
        })

    output.parent.mkdir(parents=True, exist_ok=True)
    temporary: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            "w", newline="", encoding="utf-8", delete=False,
            dir=output.parent, prefix=output.name + ".", suffix=".tmp",
        ) as stream:
            temporary = Path(stream.name)
            writer = csv.DictWriter(stream, fieldnames=OUTPUT_FIELDS, lineterminator="\n")
            writer.writeheader()
            writer.writerows(output_rows)
        os.replace(temporary, output)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    aggregate(arguments.index, arguments.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
