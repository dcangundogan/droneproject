#!/usr/bin/env python3
"""Project small-N CPU/CUDA divergence onto the large P3 cells.

Reads the immutable N=25 and N=100 `p3-parity-v1` raw CSVs and applies the
growth forecast fixed in docs/cuda-parity-architecture.md:

    q = max over common checkpoints of
        max(0, ln((error_100(H) + eps) / (error_25(H) + eps)) / ln 4)
    forecast(N, H) = (error_100(H) + eps) * (N / 100) ** q

with eps = 1e-9 m. The N=2,000 forecast reads the H=10 s checkpoint and the
N=10,000 forecast the H=2 s checkpoint. Bounds are taken from the raw rows
rather than recomputed here, so the C++ gate stays the single source of truth
for the tolerance formulas.

Per the 2026-08-30 amendment in that record, the exponent is estimated only
over checkpoints where both cells measured a nonzero divergence. Where either
measured exactly zero the ratio is set by the epsilon guard rather than by the
data. If no such checkpoint exists the forecast is reported `not_estimable`
and no substitute value is invented.

The tool never writes to its inputs. It exits nonzero when the inputs are not
two clean small cells, or when an estimable forecast exceeds the bound of the
cell it projects onto: that is the early NO-GO, taken before the schedule is
spent on the large runs.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

RAW_SCHEMA = "p3-parity-v1"
METADATA_SCHEMA = "p3-parity-metadata-v1"
EPSILON = 1e-9
SMALL_CELLS = (25, 100)
REFERENCE_DRONES = 100
AGENT_RATIO = 4.0  # 100 / 25
METRICS = ("position_rms", "position_max")
# target agent count -> the checkpoint horizon its forecast is read from
TARGETS = ((2000, 10.0), (10000, 2.0))
EXPECTED_HORIZONS = (0.02, 0.10, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0)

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

BAND_FIELDS = (
    "crash_pair_within_margin", "obstacle_sdf_within_margin",
    "warning_pair_within_margin", "separation_exact_within_margin",
    "crash_ambiguity_latched",
)


class ForecastError(Exception):
    """A refusal to forecast. Never a warning: the caller must stop."""


def parse_float(value: str, column: str, path: Path) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ForecastError(
            f"{path}: column {column} is not a number: {value!r}") from error
    if not math.isfinite(number):
        raise ForecastError(
            f"{path}: column {column} is not finite: {value!r}")
    return number


def match_horizon(value: float) -> float | None:
    for horizon in EXPECTED_HORIZONS:
        if abs(value - horizon) <= 1e-9:
            return horizon
    return None


def load_cell(path: Path) -> dict:
    if not path.is_file():
        raise ForecastError(f"{path}: raw CSV does not exist")
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise ForecastError(f"{path}: raw CSV is empty")
        if tuple(reader.fieldnames) != RAW_FIELDS:
            unexpected = set(reader.fieldnames) - set(RAW_FIELDS)
            missing = set(RAW_FIELDS) - set(reader.fieldnames)
            raise ForecastError(
                f"{path}: unexpected column layout; "
                f"unknown column(s) {sorted(unexpected)}, "
                f"missing column(s) {sorted(missing)}")
        rows = list(reader)
    if not rows:
        raise ForecastError(f"{path}: raw CSV has no rows")

    drones = set()
    by_horizon: dict[float, dict] = {}
    for row in rows:
        if row["schema_version"] != RAW_SCHEMA:
            raise ForecastError(
                f"{path}: unknown raw schema {row['schema_version']!r}, "
                f"expected {RAW_SCHEMA!r}")
        if row["outcome"] != "pass":
            raise ForecastError(
                f"{path}: small-cell outcome is {row['outcome']!r}; only a "
                "clean pass may seed a forecast")
        for field in BAND_FIELDS:
            if parse_float(row[field], field, path) != 0.0:
                raise ForecastError(
                    f"{path}: checkpoint is threshold ambiguous ({field} set); "
                    "an ambiguous small cell cannot seed a forecast")
        drones.add(int(parse_float(row["drones"], "drones", path)))
        raw_horizon = parse_float(row["horizon_seconds"], "horizon_seconds", path)
        horizon = match_horizon(raw_horizon)
        if horizon is None:
            raise ForecastError(
                f"{path}: unexpected checkpoint horizon {raw_horizon}")
        if horizon in by_horizon:
            raise ForecastError(
                f"{path}: duplicate checkpoint at horizon {horizon}")
        for metric in METRICS:
            parse_float(row[metric], metric, path)
            parse_float(row[metric + "_bound"], metric + "_bound", path)
        by_horizon[horizon] = row

    if len(drones) != 1:
        raise ForecastError(
            f"{path}: raw CSV mixes drone counts {sorted(drones)}")
    missing = [h for h in EXPECTED_HORIZONS if h not in by_horizon]
    if missing:
        raise ForecastError(f"{path}: missing checkpoint(s) {missing}")

    metadata_path = Path(str(path) + ".metadata.json")
    if not metadata_path.is_file():
        raise ForecastError(f"{metadata_path}: run manifest does not exist")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    if metadata.get("schema") != METADATA_SCHEMA:
        raise ForecastError(
            f"{metadata_path}: unknown manifest schema "
            f"{metadata.get('schema')!r}")
    if metadata.get("outcome") != "pass":
        raise ForecastError(
            f"{metadata_path}: manifest outcome is "
            f"{metadata.get('outcome')!r}; only a clean pass may seed a "
            "forecast")
    if metadata.get("crash_ambiguity_latched"):
        raise ForecastError(
            f"{metadata_path}: crash ambiguity is latched; an ambiguous small "
            "cell cannot seed a forecast")

    return {
        "path": path,
        "drones": drones.pop(),
        "rows": by_horizon,
        "metadata": metadata,
    }


def informative_horizons(small: dict, reference: dict, metric: str) -> list[float]:
    """Checkpoints where both cells actually measured a divergence.

    Where either cell measured exactly zero, the ratio is set by the epsilon
    guard rather than by the data, so it says nothing about how divergence
    scales with agent count. See the 2026-08-30 amendment in
    docs/cuda-parity-architecture.md.
    """
    return [horizon for horizon in EXPECTED_HORIZONS
            if float(small["rows"][horizon][metric]) > 0.0
            and float(reference["rows"][horizon][metric]) > 0.0]


def exponent(small: dict, reference: dict, metric: str,
             horizons: list[float]) -> float:
    """Worst growth exponent over the informative checkpoints."""
    worst = 0.0
    for horizon in horizons:
        low = float(small["rows"][horizon][metric]) + EPSILON
        high = float(reference["rows"][horizon][metric]) + EPSILON
        worst = max(worst, max(0.0, math.log(high / low) / math.log(AGENT_RATIO)))
    return worst


def build_report(small: dict, reference: dict) -> list[dict]:
    report = []
    for metric in METRICS:
        horizons = informative_horizons(small, reference, metric)
        power = exponent(small, reference, metric, horizons) if horizons else None
        for drones, horizon in TARGETS:
            row = reference["rows"][horizon]
            bound = float(row[metric + "_bound"])
            entry = {
                "metric": metric,
                "target_drones": drones,
                "source_horizon": horizon,
                "error_25": float(small["rows"][horizon][metric]),
                "error_100": float(reference["rows"][horizon][metric]),
                "informative_checkpoints": len(horizons),
                "bound": bound,
            }
            if power is None:
                # Deliberately left empty: no substitute exponent, no default
                # growth assumption, nothing that could be read as a pass.
                entry.update({"exponent": None, "forecast": None,
                              "verdict": "not_estimable"})
            else:
                forecast = (float(row[metric]) + EPSILON) *                     (drones / REFERENCE_DRONES) ** power
                entry.update({
                    "exponent": power,
                    "forecast": forecast,
                    # The gates are inclusive, so equality is within.
                    "verdict": "within" if forecast <= bound else "exceeds",
                })
            report.append(entry)
    return report


def consecutive_slopes(cell: dict, metric: str) -> list[tuple[float, float, float]]:
    """Growth of the measured error between neighbouring checkpoints."""
    slopes = []
    for earlier, later in zip(EXPECTED_HORIZONS, EXPECTED_HORIZONS[1:]):
        low = float(cell["rows"][earlier][metric]) + EPSILON
        high = float(cell["rows"][later][metric]) + EPSILON
        slopes.append((earlier, later, high / low))
    return slopes


def write_artifacts(out: Path, small: dict, reference: dict,
                    report: list[dict]) -> None:
    csv_path = out.with_suffix(".csv")
    out.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, lineterminator="\n", fieldnames=(
            "metric", "target_drones", "source_horizon", "error_25",
            "error_100", "informative_checkpoints", "exponent", "forecast",
            "bound", "verdict"))
        writer.writeheader()
        for row in report:
            writer.writerow({
                key: "" if value is None
                else repr(value) if isinstance(value, float) else value
                for key, value in row.items()})

    lines = [
        "# P3 small-N divergence forecast",
        "",
        "Generated by `paper/tools/p3_divergence_forecast.py` from the",
        "immutable N=25 and N=100 raw CSVs, before any large cell was run.",
        "The forecast is permission to spend the schedule on the large cells;",
        "it does not replace their measured gates.",
        "",
        f"- N=25 raw: `{small['path'].as_posix()}`",
        f"- N=100 raw: `{reference['path'].as_posix()}`",
        f"- epsilon: {EPSILON!r} m",
        f"- agent ratio for the exponent: {AGENT_RATIO!r}",
        "",
        "## Forecast",
        "",
        "| Metric | Target N | Source H | error(25) | error(100) | Informative | q | Forecast | Bound | Verdict |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for row in report:
        power = "n/a" if row["exponent"] is None else f"{row['exponent']:.6g}"
        forecast = ("n/a" if row["forecast"] is None
                    else f"{row['forecast']:.6g}")
        lines.append(
            f"| {row['metric']} | {row['target_drones']} | "
            f"{row['source_horizon']} s | {row['error_25']:.6g} | "
            f"{row['error_100']:.6g} | {row['informative_checkpoints']} | "
            f"{power} | {forecast} | {row['bound']:.6g} | "
            f"{row['verdict']} |")
    if any(row["verdict"] == "not_estimable" for row in report):
        lines += [
            "",
            "> **The forecast is not estimable.** No checkpoint had a measured",
            "> divergence in both cells, so the growth exponent would only",
            "> describe the epsilon guard. Per the 2026-08-30 amendment in",
            "> `docs/cuda-parity-architecture.md` no substitute value is used:",
            "> the large cells are gated only by their own measured bounds, and",
            "> the early-stop protection the schedule assumed does not apply.",
        ]

    lines += ["", "## Consecutive-checkpoint growth", "",
              "Reported so the fitted exponent is not the only visible",
              "description of how the divergence grows.", ""]
    for cell in (small, reference):
        for metric in METRICS:
            lines.append(f"### N={cell['drones']}, {metric}")
            lines.append("")
            lines.append("| From H | To H | Ratio |")
            lines.append("|---:|---:|---:|")
            for earlier, later, ratio in consecutive_slopes(cell, metric):
                lines.append(f"| {earlier} s | {later} s | {ratio:.6g} |")
            lines.append("")

    # Evidence artifacts are hashed byte-for-byte, so the line ending is
    # fixed to LF rather than left to the platform default.
    with out.open("w", newline="\n", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--small", action="append", required=True,
                        help="raw p3-parity-v1 CSV for a small cell; give both")
    parser.add_argument("--out", required=True,
                        help="Markdown record to write; a sibling .csv is "
                             "written beside it")
    arguments = parser.parse_args(argv)

    try:
        inputs = [Path(value).resolve() for value in arguments.small]
        if len(inputs) != len(SMALL_CELLS):
            raise ForecastError(
                f"expected {len(SMALL_CELLS)} --small inputs, got {len(inputs)}")
        out = Path(arguments.out).resolve()

        protected = set()
        for path in inputs:
            protected.add(path)
            protected.add(Path(str(path) + ".metadata.json"))
        if out in protected or out.with_suffix(".csv") in protected:
            raise ForecastError(
                "output path aliases a raw input; raw evidence is immutable")

        cells = {}
        for path in inputs:
            cell = load_cell(path)
            if cell["drones"] in cells:
                raise ForecastError(
                    f"drone count {cell['drones']} was supplied twice")
            cells[cell["drones"]] = cell
        if set(cells) != set(SMALL_CELLS):
            raise ForecastError(
                f"expected drone counts {sorted(SMALL_CELLS)}, "
                f"got {sorted(cells)}")

        report = build_report(cells[25], cells[REFERENCE_DRONES])
        exceeded = [row for row in report if row["verdict"] == "exceeds"]
        if exceeded:
            for row in exceeded:
                print(
                    f"NO-GO: {row['metric']} forecast at N={row['target_drones']}"
                    f" is {row['forecast']:.6g} m and exceeds the "
                    f"{row['bound']:.6g} m bound at H={row['source_horizon']} s",
                    file=sys.stderr)
            return 1

        write_artifacts(out, cells[25], cells[REFERENCE_DRONES], report)
        estimable = [row for row in report if row["verdict"] != "not_estimable"]
        if not estimable:
            # Never summarise this as a pass: nothing was projected.
            print(f"forecast written to {out}: NOT ESTIMABLE for all "
                  f"{len(report)} projections; no checkpoint had a measured "
                  "divergence in both cells. The large cells are gated only "
                  "by their own measured bounds.")
        elif len(estimable) != len(report):
            print(f"forecast written to {out}: {len(estimable)} projection(s) "
                  f"within bound, {len(report) - len(estimable)} not estimable")
        else:
            print(f"forecast written to {out} "
                  f"({len(report)} projections, all within)")
        return 0
    except ForecastError as error:
        print(f"p3-divergence-forecast: {error}", file=sys.stderr)
        return 2
    except json.JSONDecodeError as error:
        print(f"p3-divergence-forecast: malformed manifest: {error}",
              file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
