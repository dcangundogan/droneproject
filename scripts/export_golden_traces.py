#!/usr/bin/env python3
"""Export deterministic Python-simulator traces for native parity tests."""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import datetime as dt
import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Callable

import numpy as np


FORMAT_NAME = "paralleldrone-golden-trace"
FORMAT_VERSION = 1
# Final revision of the retired Python simulator. The exporter intentionally
# refuses another revision so newly generated fixtures always name one oracle.
ORACLE_COMMIT = "86527bb8e6ab3185ac7fe30a4d0958eef569f313"
FIELDS = (
    ("position", 3),
    ("velocity", 3),
    ("target", 3),
    ("battery", 1),
    ("health", 1),
    ("armed", 1),
    ("crashed", 1),
)
PHYSICS_FIELDS = (
    ("position", 3),
    ("velocity", 3),
    ("orientation", 3),
    ("motor_state", 4),
    ("velocity_command", 3),
    ("battery", 1),
    ("health", 1),
    ("armed", 1),
)
DEFAULT_DRONE_COUNTS = (25, 100, 1000)
DEFAULT_SCENARIOS = (
    "takeoff_hover",
    "formation_grid",
    "formation_circle",
    "formation_v",
    "formation_column",
    "formation_arrow",
    "formation_helix",
    "formation_rings",
    "formation_transition",
    "waypoint_obstacles",
    "crash_cascade",
)
PHASE2_SCENARIOS = ("phase2_takeoff_hover", "phase2_waypoint")
ALL_SCENARIOS = DEFAULT_SCENARIOS + PHASE2_SCENARIOS


class _NullLogger:
    def setup_drone_session(self, _count: int) -> None:
        pass

    def update_main_log(self, _fps: float, _count: int) -> None:
        pass

    def log_drone_data(self, *_args, **_kwargs) -> None:
        pass


def _source_revision(source_root: Path) -> dict[str, object]:
    def git(*args: str) -> str:
        result = subprocess.run(
            ["git", "-c", f"safe.directory={source_root.resolve()}", *args],
            cwd=source_root, text=True,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False,
        )
        return result.stdout.strip() if result.returncode == 0 else "unknown"

    return {
        "root": str(source_root.resolve()),
        "commit": git("rev-parse", "HEAD"),
        "dirty": bool(git("status", "--porcelain")),
    }


def _verify_oracle_source(source_root: Path) -> None:
    revision = _source_revision(source_root)
    if revision["commit"] != ORACLE_COMMIT:
        raise RuntimeError(
            "golden traces must come from retired Python oracle "
            f"{ORACLE_COMMIT}; source checkout is at {revision['commit']}"
        )
    changed_engine = subprocess.run(
        [
            "git", "-c", f"safe.directory={source_root.resolve()}",
            "status", "--porcelain", "--", "paralleldrone",
        ],
        cwd=source_root,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    if changed_engine.returncode != 0 or changed_engine.stdout.strip():
        raise RuntimeError(
            "retired Python oracle has local engine changes; restore paralleldrone/ "
            "before exporting provenance fixtures"
        )


def _install_source(source_root: Path):
    required = source_root / "paralleldrone" / "gpu" / "simulation.py"
    if not required.is_file():
        raise FileNotFoundError(f"Python simulator not found: {required}")
    sys.path.insert(0, str(source_root))

    from paralleldrone.gpu import simulation as simulation_module

    simulation_module.get_logger = lambda: _NullLogger()
    return simulation_module


def _seed_all(seed: int, simulation_module) -> None:
    np.random.seed(seed)
    if simulation_module.GPU_AVAILABLE:
        simulation_module.cp.random.seed(seed)


def _prepare_sim(simulation_module, count: int, seed: int):
    _seed_all(seed, simulation_module)
    sim = simulation_module.GPUSwarmSimulation(
        num_drones=count, enable_sensors=False, mode="CPU",
    )
    # Formation planning is normally asynchronous. Golden generation runs it
    # inline so identical seeds cannot differ because of worker scheduling.
    if sim._formation_executor is not None:
        sim._formation_executor.shutdown()
        sim._formation_executor = None
    sim.reset()
    return sim


def _scenario_schedule(sim, name: str, ticks: int) -> Callable[[int], None]:
    action_tick = max(1, ticks // 4)
    transition_tick = max(action_tick + 1, ticks // 2)

    if name == "crash_cascade":
        sim.set_obstacles([])
        sim.arm_all()
        positions = np.zeros((sim.num_drones, 3), dtype=np.float32)
        positions[:, 0] = np.arange(sim.num_drones, dtype=np.float32) * 10.0
        positions[:, 2] = 5.0
        sim.physics.positions[:] = positions
        sim.controller.targets[:] = positions

        def crash_action(tick: int) -> None:
            if tick == action_tick:
                sim.physics.positions[0] = (0.0, 0.0, 5.0)
                sim.physics.positions[1] = (0.1, 0.0, 5.0)
            elif tick == transition_tick and sim.num_drones >= 3:
                # Drone 2 enters the wreck radius after drones 0/1 have
                # crashed. The Python cascade mask must keep drone 2 live.
                sim.physics.positions[2] = (0.2, 0.0, 5.0)

        return crash_action

    if name in PHASE2_SCENARIOS:
        sim.set_obstacles([])
        sim.reset()

    sim.takeoff(8.0)

    actions: dict[str, Callable[[], None]] = {
        "formation_grid": sim.formation_grid,
        "formation_circle": sim.formation_circle,
        "formation_v": sim.formation_v,
        "formation_column": sim.formation_column,
        "formation_arrow": sim.formation_arrow,
        "formation_helix": sim.formation_helix,
        "formation_rings": sim.formation_rings,
        "waypoint_obstacles": lambda: sim.set_waypoint(35.0, 35.0, 8.0),
        "phase2_waypoint": lambda: sim.set_waypoint(35.0, 35.0, 8.0),
    }

    if name in ("takeoff_hover", "phase2_takeoff_hover"):
        return lambda _tick: None
    if name == "formation_transition":
        def transition_action(tick: int) -> None:
            if tick == action_tick:
                sim.formation_grid()
            elif tick == transition_tick:
                sim.formation_circle()

        return transition_action
    if name not in actions:
        raise ValueError(f"unknown scenario: {name}")

    action = actions[name]
    return lambda tick: action() if tick == action_tick else None


def _frame_from_state(state: dict, count: int) -> np.ndarray:
    frame = np.empty((count, sum(width for _, width in FIELDS)), dtype="<f4")
    offset = 0
    for key, width in FIELDS:
        source_key = {
            "position": "positions",
            "velocity": "velocities",
            "target": "targets",
        }.get(key, key)
        values = np.asarray(state[source_key], dtype=np.float32)
        if width == 1:
            values = values.reshape(count, 1)
        frame[:, offset:offset + width] = values
        offset += width
    return frame


def _manifest_fields(fields=FIELDS) -> list[dict[str, object]]:
    result = []
    offset = 0
    for name, components in fields:
        result.append({"name": name, "components": components, "offset": offset})
        offset += components
    return result


def export_one(
    simulation_module,
    source_root: Path,
    output_dir: Path,
    scenario: str,
    count: int,
    duration: float,
    seed: int,
) -> Path:
    sim = _prepare_sim(simulation_module, count, seed)
    tick_count = int(round(duration / sim.control_dt))
    if tick_count < 1:
        sim.shutdown()
        raise ValueError("duration must contain at least one 0.02 s control tick")

    before_step = _scenario_schedule(sim, scenario, tick_count)
    stem = f"{scenario}_n{count}_seed{seed}"
    binary_path = output_dir / f"{stem}.bin"
    temporary_path = binary_path.with_suffix(".bin.tmp")
    manifest_path = output_dir / f"{stem}.json"

    output_dir.mkdir(parents=True, exist_ok=True)
    try:
        with temporary_path.open("wb") as stream:
            for tick in range(tick_count):
                before_step(tick)
                sim.step()
                _frame_from_state(sim.get_state(include_sensors=False), count).tofile(stream)
        temporary_path.replace(binary_path)

        stride = sum(width for _, width in FIELDS)
        manifest = {
            "format": FORMAT_NAME,
            "version": FORMAT_VERSION,
            "dtype": "<f4",
            "layout": "tick-major,drone-major,field-major",
            "fields": _manifest_fields(),
            "shape": [tick_count, count, stride],
            "scenario": scenario,
            "seed": seed,
            "duration": tick_count * sim.control_dt,
            "control_dt": sim.control_dt,
            "physics_dt": sim.config.physics_dt,
            "binary_file": binary_path.name,
            "binary_bytes": binary_path.stat().st_size,
            "config": dataclasses.asdict(sim.config),
            "source": _source_revision(source_root),
            "generated_at_utc": dt.datetime.now(dt.UTC).isoformat(),
        }
        manifest_path.write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8",
        )
    finally:
        with contextlib.suppress(FileNotFoundError):
            temporary_path.unlink()
        sim.shutdown()
    return manifest_path


def export_physics_substep(
    simulation_module, source_root: Path, output_dir: Path, count: int, seed: int,
) -> Path:
    """Write tick 0 inputs and tick 1 Python output for one physics substep."""
    _seed_all(seed, simulation_module)
    rng = np.random.default_rng(seed)
    config = simulation_module.SimulationConfig(num_drones=count, enable_sensors=False)
    physics = simulation_module.GPUPhysicsEngine(config, xp=np)

    physics.positions[:] = rng.uniform(-20.0, 20.0, (count, 3)).astype(np.float32)
    physics.positions[:, 2] = rng.uniform(0.05, 20.0, count).astype(np.float32)
    physics.velocities[:] = rng.uniform(-2.0, 2.0, (count, 3)).astype(np.float32)
    physics.orientations[:] = rng.uniform(-0.2, 0.2, (count, 3)).astype(np.float32)
    physics.motor_states[:] = rng.uniform(0.0, 1.0, (count, 4)).astype(np.float32)
    physics.velocity_commands[:] = rng.uniform(-5.0, 5.0, (count, 3)).astype(np.float32)
    physics.velocity_commands[:, 2] = rng.uniform(-6.0, 6.0, count).astype(np.float32)
    physics.battery[:] = rng.uniform(20.0, 100.0, count).astype(np.float32)
    physics.health[:] = rng.uniform(40.0, 100.0, count).astype(np.float32)
    physics.armed[:] = (np.arange(count) % 3) != 0

    def frame() -> np.ndarray:
        arrays = {
            "position": physics.positions,
            "velocity": physics.velocities,
            "orientation": physics.orientations,
            "motor_state": physics.motor_states,
            "velocity_command": physics.velocity_commands,
            "battery": physics.battery,
            "health": physics.health,
            "armed": physics.armed,
        }
        result = np.empty((count, sum(width for _, width in PHYSICS_FIELDS)), dtype="<f4")
        offset = 0
        for name, width in PHYSICS_FIELDS:
            values = np.asarray(arrays[name], dtype=np.float32).reshape(count, width)
            result[:, offset:offset + width] = values
            offset += width
        return result

    initial = frame()
    physics.step(dt=config.physics_dt)
    expected = frame()
    stem = f"physics_substep_n{count}_seed{seed}"
    binary_path = output_dir / f"{stem}.bin"
    manifest_path = output_dir / f"{stem}.json"
    output_dir.mkdir(parents=True, exist_ok=True)
    with binary_path.open("wb") as stream:
        initial.tofile(stream)
        expected.tofile(stream)

    stride = initial.shape[1]
    manifest = {
        "format": FORMAT_NAME,
        "version": FORMAT_VERSION,
        "dtype": "<f4",
        "layout": "tick-major,drone-major,field-major",
        "fields": _manifest_fields(PHYSICS_FIELDS),
        "shape": [2, count, stride],
        "scenario": "physics_substep",
        "seed": seed,
        "duration": config.physics_dt,
        "control_dt": 0.02,
        "physics_dt": config.physics_dt,
        "binary_file": binary_path.name,
        "binary_bytes": binary_path.stat().st_size,
        "config": dataclasses.asdict(config),
        "source": _source_revision(source_root),
        "generated_at_utc": dt.datetime.now(dt.UTC).isoformat(),
    }
    manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8",
    )
    return manifest_path


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source-root", type=Path,
        default=os.environ.get("PARALLELDRONE_SOURCE_ROOT"),
        required="PARALLELDRONE_SOURCE_ROOT" not in os.environ,
        help="checkout containing the Python paralleldrone package",
    )
    parser.add_argument("--output-dir", type=Path, default=Path("golden-traces"))
    parser.add_argument("--drones", type=int, nargs="+", default=DEFAULT_DRONE_COUNTS)
    parser.add_argument("--scenarios", nargs="+", choices=ALL_SCENARIOS, default=DEFAULT_SCENARIOS)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--physics-substep", action="store_true",
        help="export the two-frame single-physics-substep parity fixture",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    source_root = args.source_root.resolve()
    output_dir = args.output_dir.resolve()
    _verify_oracle_source(source_root)
    simulation_module = _install_source(source_root)

    manifests = []
    if args.physics_substep:
        for count in args.drones:
            print(f"[golden] physics_substep n={count}")
            manifests.append(export_physics_substep(
                simulation_module, source_root, output_dir, count, args.seed,
            ).name)
        scenarios = ()
    else:
        scenarios = args.scenarios
    for count in args.drones:
        if count < 3:
            raise ValueError("at least three drones are required for the cascade trace")
        for scenario in scenarios:
            print(f"[golden] scenario={scenario} n={count} duration={args.duration:.3f}s")
            manifest = export_one(
                simulation_module, source_root, output_dir,
                scenario, count, args.duration, args.seed,
            )
            manifests.append(manifest.name)

    index_path = output_dir / "index.json"
    existing_manifests: list[str] = []
    if index_path.is_file():
        with contextlib.suppress(json.JSONDecodeError, OSError, KeyError, TypeError):
            existing = json.loads(index_path.read_text(encoding="utf-8"))
            if existing["format"] == "paralleldrone-golden-trace-index":
                existing_manifests = list(existing["manifests"])
    merged_manifests = existing_manifests + [
        name for name in manifests if name not in existing_manifests
    ]
    index = {
        "format": "paralleldrone-golden-trace-index",
        "version": FORMAT_VERSION,
        "manifests": merged_manifests,
    }
    index_path.write_text(
        json.dumps(index, indent=2, sort_keys=True) + "\n", encoding="utf-8",
    )
    print(f"[golden] wrote {len(manifests)} trace(s) to {output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
