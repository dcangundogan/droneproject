#!/usr/bin/env python3
"""Plot versioned P1 or historical native swarm benchmark CSV data."""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path


HISTORICAL_COLUMNS = {"drones", "backend", "search", "median_ms", "p99_ms"}
P1_COLUMNS = {
    "schema_version",
    "mode",
    "backend",
    "search",
    "drones",
    "seed",
    "repeat",
    "samples",
    "warmup",
    "simulated_seconds_per_sample",
    "mean_ms",
    "median_ms",
    "p95_ms",
    "p99_ms",
    "stddev_ms",
    "min_ms",
    "max_ms",
    "rtf",
    "status",
}


def load_rows(path: Path) -> list[dict[str, object]]:
    with path.open(newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        columns = set(reader.fieldnames or [])
        if columns not in (HISTORICAL_COLUMNS, P1_COLUMNS):
            raise ValueError(
                "expected historical columns "
                f"{sorted(HISTORICAL_COLUMNS)} or P1 columns {sorted(P1_COLUMNS)}, "
                f"got {reader.fieldnames}"
            )
        p1_schema = columns == P1_COLUMNS
        rows: list[dict[str, object]] = []
        for source_row in reader:
            if p1_schema:
                if source_row["schema_version"] != "p1-v1":
                    raise ValueError(
                        f"unsupported schema_version: {source_row['schema_version']}"
                    )
                if source_row["status"] != "ok" or source_row["repeat"] != "aggregate":
                    continue
            rows.append(
                {
                    "mode": source_row["mode"] if p1_schema else "backend-historical",
                    "drones": int(source_row["drones"]),
                    "backend": source_row["backend"],
                    "search": source_row["search"].replace("allpairs", "all-pairs"),
                    "median_ms": float(source_row["median_ms"]),
                    "p99_ms": float(source_row["p99_ms"]),
                }
            )
    if not rows:
        raise ValueError(f"benchmark CSV is empty: {path}")
    return rows


def plot(rows: list[dict[str, object]], output: Path) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as error:
        raise SystemExit("plotting requires matplotlib: python -m pip install matplotlib") from error

    series: dict[tuple[str, str, str], list[dict[str, object]]] = defaultdict(list)
    for row in rows:
        series[(str(row["mode"]), str(row["backend"]), str(row["search"]))].append(row)

    colors = {"cpu": "tab:blue", "gpu": "tab:orange"}
    markers = {"grid": "o", "all-pairs": "s"}
    line_styles = {"backend": "-", "end-to-end": "--", "backend-historical": ":"}
    figure, (median_axis, p99_axis) = plt.subplots(1, 2, figsize=(12, 5), sharex=True)
    for (mode, backend, search), values in sorted(series.items()):
        values.sort(key=lambda row: int(row["drones"]))
        drones = [int(row["drones"]) for row in values]
        label = f"{mode} · {backend.upper()} · {search}"
        style = {
            "color": colors.get(backend),
            "marker": markers.get(search, "o"),
            "linestyle": line_styles.get(mode, "-"),
            "label": label,
        }
        median_axis.plot(drones, [float(row["median_ms"]) for row in values], **style)
        p99_axis.plot(drones, [float(row["p99_ms"]) for row in values], **style)

    for axis, title in ((median_axis, "Median"), (p99_axis, "p99")):
        axis.set_xscale("log")
        axis.set_yscale("log")
        axis.set_xlabel("Drone count")
        axis.set_ylabel("Measured sample wall time (ms)")
        axis.set_title(title)
        axis.grid(True, which="both", alpha=0.25)
        axis.legend()
    figure.suptitle("Paralleldrone benchmark modes (not directly interchangeable)")
    figure.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=180)
    print(output)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "csv",
        type=Path,
        nargs="+",
        help="one or more CSV files written by swarm-benchmark --csv",
    )
    parser.add_argument("--output", type=Path, default=Path("out/benchmark.png"))
    return parser.parse_args()


def main() -> int:
    arguments = parse_args()
    rows = [row for path in arguments.csv for row in load_rows(path)]
    plot(rows, arguments.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
