#!/usr/bin/env python3
"""Plot median and p99 timings emitted by the native swarm benchmark."""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path


REQUIRED_COLUMNS = {"drones", "backend", "search", "median_ms", "p99_ms"}


def load_rows(path: Path) -> list[dict[str, object]]:
    with path.open(newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        if reader.fieldnames is None or set(reader.fieldnames) != REQUIRED_COLUMNS:
            raise ValueError(
                f"expected columns {sorted(REQUIRED_COLUMNS)}, got {reader.fieldnames}"
            )
        rows: list[dict[str, object]] = []
        for source_row in reader:
            rows.append(
                {
                    "drones": int(source_row["drones"]),
                    "backend": source_row["backend"],
                    "search": source_row["search"],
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

    series: dict[tuple[str, str], list[dict[str, object]]] = defaultdict(list)
    for row in rows:
        series[(str(row["backend"]), str(row["search"]))].append(row)

    colors = {"cpu": "tab:blue", "gpu": "tab:orange"}
    markers = {"grid": "o", "allpairs": "s"}
    figure, (median_axis, p99_axis) = plt.subplots(1, 2, figsize=(12, 5), sharex=True)
    for (backend, search), values in sorted(series.items()):
        values.sort(key=lambda row: int(row["drones"]))
        drones = [int(row["drones"]) for row in values]
        label = f"{backend.upper()} {search}"
        style = {
            "color": colors.get(backend),
            "marker": markers.get(search, "o"),
            "label": label,
        }
        median_axis.plot(drones, [float(row["median_ms"]) for row in values], **style)
        p99_axis.plot(drones, [float(row["p99_ms"]) for row in values], **style)

    for axis, title in ((median_axis, "Median"), (p99_axis, "p99")):
        axis.set_xscale("log")
        axis.set_yscale("log")
        axis.set_xlabel("Drone count")
        axis.set_ylabel("Control tick (ms)")
        axis.set_title(title)
        axis.grid(True, which="both", alpha=0.25)
        axis.legend()
    figure.suptitle("Paralleldrone native benchmark")
    figure.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=180)
    print(output)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="CSV written by swarm-benchmark --csv")
    parser.add_argument("--output", type=Path, default=Path("out/benchmark.png"))
    return parser.parse_args()


def main() -> int:
    arguments = parse_args()
    plot(load_rows(arguments.csv), arguments.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
