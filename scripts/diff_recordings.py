#!/usr/bin/env python3
"""Compare the first matching protocol envelopes in Python/C++ JSONL files."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


VOLATILE = {"meta.start_time", "obstacles.t"}


def load(path: Path) -> dict[str, dict[str, Any]]:
    result: dict[str, dict[str, Any]] = {}
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            envelope = json.loads(line)
            result.setdefault(envelope["type"], envelope)
    return result


def compare(left: Any, right: Any, path: str, tolerance: float) -> float:
    if path in VOLATILE:
        return 0.0
    if isinstance(left, dict):
        if not isinstance(right, dict) or left.keys() != right.keys():
            raise AssertionError(f"{path}: object keys differ")
        return max((compare(left[key], right[key], f"{path}.{key}", tolerance)
                    for key in left), default=0.0)
    if isinstance(left, list):
        if not isinstance(right, list) or len(left) != len(right):
            raise AssertionError(f"{path}: array shape differs")
        return max((compare(a, b, f"{path}[{index}]", tolerance)
                    for index, (a, b) in enumerate(zip(left, right))), default=0.0)
    if isinstance(left, bool) or isinstance(right, bool):
        if type(left) is not type(right) or left != right:
            raise AssertionError(f"{path}: boolean differs ({left!r} != {right!r})")
        return 0.0
    if isinstance(left, (int, float)) and isinstance(right, (int, float)):
        difference = abs(float(left) - float(right))
        if not math.isfinite(difference) or difference > tolerance:
            raise AssertionError(
                f"{path}: numeric difference {difference:g} exceeds {tolerance:g}"
            )
        return difference
    if type(left) is not type(right) or left != right:
        raise AssertionError(f"{path}: value differs ({left!r} != {right!r})")
    return 0.0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("python_jsonl", type=Path)
    parser.add_argument("native_jsonl", type=Path)
    parser.add_argument("--tolerance", type=float, default=1e-6)
    args = parser.parse_args()
    python = load(args.python_jsonl)
    native = load(args.native_jsonl)
    if python.keys() != native.keys():
        raise AssertionError(f"envelope types differ: {python.keys()} != {native.keys()}")
    maximum = 0.0
    for envelope_type in python:
        maximum = max(maximum, compare(
            python[envelope_type], native[envelope_type],
            envelope_type, args.tolerance,
        ))
    print(f"recordings match; maximum absolute numeric difference={maximum:.9g}")


if __name__ == "__main__":
    main()
