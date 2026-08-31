#!/usr/bin/env python3
"""Validate P2 experiment outputs and create a separate long-form aggregate."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import tempfile
from collections import defaultdict
from fractions import Fraction
from pathlib import Path


# p4-v1 adds scenario_steps_gated. p2-v1 is still accepted so that recorded P2
# evidence keeps aggregating to the values it was published with.
RAW_SCHEMA = "p4-v1"
LEGACY_RAW_SCHEMA = "p2-v1"
METADATA_SCHEMA = "p2-metadata-v1"
_RAW_FIELDS_HEAD = (
    "schema_version", "run_id", "seed", "backend", "neighbor_search",
    "drone_count", "scenario", "sample_time", "state_time", "active_count",
    "total_count", "center_x", "center_y", "center_z", "swarm_radius",
    "average_altitude", "average_speed", "minimum_separation",
    "minimum_separation_status", "average_formation_error",
    "separation_warning_pairs", "cumulative_crashes",
    "cumulative_conservative_contacts", "total_path_length",
    "mean_path_length", "scenario_step", "scenario_step_count",
)
_RAW_FIELDS_TAIL = ("completion_status", "completion_time", "deadlock")
RAW_FIELDS_BY_SCHEMA = {
    LEGACY_RAW_SCHEMA: _RAW_FIELDS_HEAD + _RAW_FIELDS_TAIL,
    RAW_SCHEMA: _RAW_FIELDS_HEAD + ("scenario_steps_gated",) + _RAW_FIELDS_TAIL,
}
RAW_FIELDS = RAW_FIELDS_BY_SCHEMA[LEGACY_RAW_SCHEMA]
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
    "controller",
    "formation_spacing",
    "metric",
    "status",
    "value",
    "group_count",
    "group_mean",
    "group_stddev",
    "group_ci95",
    "group_ci95_t",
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


def exact_mean(values) -> float:
    """Arithmetic mean, computed exactly and rounded once.

    The standard library's fmean and stdev changed their internal rounding
    between Python versions, so an aggregate produced on one interpreter did
    not reproduce digit-for-digit on another. Accumulating in Fraction and
    converting once makes every reported value depend only on IEEE 754, so a
    derived artifact is reproducible wherever it is regenerated.
    """
    return float(sum(map(Fraction, values)) / len(values))


def exact_sample_variance(values) -> Fraction:
    """Sample variance with the n-1 denominator, exactly."""
    count = len(values)
    if count < 2:
        raise ValueError("sample variance needs at least two values")
    mean = sum(map(Fraction, values)) / count
    total = sum((Fraction(value) - mean) ** 2 for value in values)
    return total / (count - 1)


def sample_stdev(values) -> float:
    """Sample standard deviation: an exact variance and one rounded square root."""
    return math.sqrt(float(exact_sample_variance(values)))


def _beta_continued_fraction(a: float, b: float, x: float) -> float:
    """Lentz's modified continued fraction for the incomplete beta function."""
    tiny = 1.0e-300
    qab = a + b
    qap = a + 1.0
    qam = a - 1.0
    c = 1.0
    d = 1.0 - qab * x / qap
    if abs(d) < tiny:
        d = tiny
    d = 1.0 / d
    h = d
    for iteration in range(1, 400):
        m2 = 2 * iteration
        numerator = (
            iteration * (b - iteration) * x / ((qam + m2) * (a + m2))
        )
        d = 1.0 + numerator * d
        if abs(d) < tiny:
            d = tiny
        c = 1.0 + numerator / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        h *= d * c
        numerator = (
            -(a + iteration) * (qab + iteration) * x
            / ((a + m2) * (qap + m2))
        )
        d = 1.0 + numerator * d
        if abs(d) < tiny:
            d = tiny
        c = 1.0 + numerator / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1.0e-16:
            break
    return h


def regularised_incomplete_beta(a: float, b: float, x: float) -> float:
    """I_x(a, b), the regularised incomplete beta function.

    Implemented here rather than taken from SciPy, which is not available on
    the campaign machine. Pinned in the tests against closed-form values and
    against the reflection identity I_x(a, b) = 1 - I_{1-x}(b, a).
    """
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    front = math.exp(
        math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b)
        + a * math.log(x) + b * math.log1p(-x)
    )
    # The continued fraction converges quickly only on one side of this point,
    # so the reflection identity carries the other side.
    if x < (a + 1.0) / (a + b + 2.0):
        return front * _beta_continued_fraction(a, b, x) / a
    return 1.0 - front * _beta_continued_fraction(b, a, 1.0 - x) / b


def student_t_quantile_975(degrees_of_freedom: int) -> float:
    """Two-sided 95% Student-t critical value.

    Found by bisection on the exact tail probability
    P(|T| > t) = I_{v/(v+t^2)}(v/2, 1/2) rather than read from a table, so
    every degrees-of-freedom value the campaign uses is available at full
    precision without a SciPy dependency. Verified in the tests against
    published values at v = 1, 2, 3, 4, 9, 29 and 100.
    """
    if degrees_of_freedom < 1:
        raise ValueError("degrees of freedom must be at least 1")

    def two_sided_tail(t: float) -> float:
        x = degrees_of_freedom / (degrees_of_freedom + t * t)
        return regularised_incomplete_beta(0.5 * degrees_of_freedom, 0.5, x)

    low = 0.0
    high = 1.0e4
    for _ in range(200):
        middle = 0.5 * (low + high)
        if two_sided_tail(middle) > 0.05:
            low = middle
        else:
            high = middle
    return 0.5 * (low + high)


def student_t_half_width(values):
    """Half-width of the two-sided 95% Student-t CI on the mean.

    The interval is on the mean and relies on the central limit theorem at the
    campaign's repeat counts; it is not a claim that the underlying
    distribution is normal. Returns "unavailable" below two samples, where the
    sample standard deviation is undefined.
    """
    count = len(values)
    if count < 2:
        return "unavailable"
    return (
        student_t_quantile_975(count - 1)
        * sample_stdev(values)
        / math.sqrt(count)
    )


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
    raw_schema = manifest.get("raw_csv_schema")
    if raw_schema not in RAW_FIELDS_BY_SCHEMA:
        raise ValueError(f"invalid manifest raw schema for {row['run_id']}")
    expected_fields = list(RAW_FIELDS_BY_SCHEMA[raw_schema])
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
            if reader.fieldnames != expected_fields:
                raise ValueError(f"invalid raw header for {row['run_id']}")
            terminal = None
            row_count = 0
            for terminal in reader:
                row_count += 1
                if None in terminal or any(value is None for value in terminal.values()):
                    raise ValueError(f"invalid raw row width for {row['run_id']}")
                if terminal.get("schema_version") != raw_schema:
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
            # P2 indexes predate both campaign axes. Absent columns are read
            # as the single shipped level, so recorded P2 evidence keeps
            # aggregating to the same values.
            "controller": index_row.get("controller", "apf-full"),
            "formation_spacing": index_row.get("formation_spacing", "automatic"),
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
                index_row["scenario"], index_row["neighbor_search"],
                index_row.get("controller", "apf-full"),
                index_row.get("formation_spacing", "automatic"), metric,
            )
            groups[key].append(value)

    for key, values in sorted(groups.items()):
        backend, count, scenario, search, controller, spacing, metric = key
        sample_count = len(values)
        mean = exact_mean(values)
        if sample_count >= 2:
            stddev: float | str = sample_stdev(values)
            # group_ci95 keeps its recorded normal-approximation definition so
            # docs/evidence/p2-sample/aggregate.csv stays reproducible. The
            # Student-t interval the P4 tables cite is reported beside it.
            ci95: float | str = 1.96 * stddev / math.sqrt(sample_count)
        else:
            stddev = "unavailable"
            ci95 = "unavailable"
        ci95_t = student_t_half_width(values)
        output_rows.append({
            "record_type": "group",
            "run_id": "",
            "backend": backend,
            "drone_count": count,
            "scenario": scenario,
            "seed": "",
            "neighbor_search": search,
            "controller": controller,
            "formation_spacing": spacing,
            "metric": metric,
            "status": "success",
            "value": "",
            "group_count": sample_count,
            "group_mean": repr(mean),
            "group_stddev": repr(stddev) if isinstance(stddev, float) else stddev,
            "group_ci95": repr(ci95) if isinstance(ci95, float) else ci95,
            "group_ci95_t": repr(ci95_t) if isinstance(ci95_t, float) else ci95_t,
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
