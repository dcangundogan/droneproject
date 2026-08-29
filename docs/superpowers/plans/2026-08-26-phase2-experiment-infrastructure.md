# P2 Experiment Infrastructure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a deterministic, fixed-simulated-time experiment pipeline that records mission metrics and complete run metadata, executes parameter matrices, and aggregates results without allocating or performing file I/O on the simulation control tick.

**Architecture:** `drone-sim` remains the owner of execution cadence. It advances an integer number of CPU (`0.02 s`) or pre-parity CUDA (`0.004 s`) ticks, samples `OperationsMonitor` and `MetricsRecorder` at requested cadence boundaries, and drains a fixed-capacity background CSV writer before creating a metadata sidecar. Seeded spawn initialization lives in `Simulation`; batch orchestration stays in PowerShell and offline aggregation stays under `paper/tools/`.

**Tech Stack:** C++20, Catch2 3, CMake/CTest, PowerShell 7/Windows PowerShell 5.1-compatible scripting, Python 3 standard library.

**Spec:** `docs/superpowers/specs/2026-08-26-phase2-experiment-infrastructure-design.md`

**Status:** Complete on 2026-08-26. Acceptance evidence is recorded in
`docs/evidence/p2-experiment-infrastructure.md`.

## Global Constraints

- Preserve seed `42` byte-for-byte as the legacy `Simulation` spawn layout and keep every existing CPU golden-trace tolerance unchanged.
- CPU ticks are exactly `0.02 s`; pre-parity CUDA ticks are exactly `0.004 s`; positive durations must be integer multiples of the active tick.
- Metrics require a positive simulated duration and use stable schema `p2-v1`; metadata uses `p2-metadata-v1`.
- The producer path performs no file I/O and no heap allocation after recorder construction/warm-up.
- The conservative contact threshold is `2 * (arm_length + prop_diameter / 2) = 0.654 m`; it never changes the legacy `0.3 m` crash trigger.
- Do not add Python files under `scripts/`; aggregation belongs under `paper/tools/`.
- A dropped metric row or writer failure makes the run and batch cell fail while preserving diagnostic output.

---

### Task 1: CLI and exact tick-duration contract

**Files:**
- Modify: `src/app/options.hpp`
- Modify: `src/app/options.cpp`
- Create: `src/app/experiment.hpp`
- Create: `src/app/experiment.cpp`
- Modify: `tests/test_options.cpp`
- Create: `tests/test_experiment.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `RunnerOptions::{metrics, metadata, metrics_period, duration}` plus `std::uint64_t tick_count_for_duration(double duration, double tick_seconds)` and `double tick_seconds_for(BackendKind)`.
- Consumes: `BackendKind`, existing option parser, and existing `RunnerOptions::duration` callers.

- [ ] **Step 1: Write failing option tests** for `--sim-duration`, the compatible `--duration` alias, equal aliases, conflicting aliases, `--metrics`, `--metadata`, `--metrics-period`, and rejection of metrics without positive duration. Assert a default period of `0.25`.
- [ ] **Step 2: Run the option tests and verify failure.**

  Run: `ctest --preset windows-msvc -R runner.*p2 --output-on-failure`

  Expected: FAIL because the P2 fields/options do not exist.

- [ ] **Step 3: Implement parsing and validation.** Track each duration spelling with a local `std::optional<double>` so equal aliases are accepted and unequal aliases throw `"--duration and --sim-duration must match"`. Reject non-finite/negative durations, non-finite/non-positive metrics periods, and metrics with zero duration. Derive the default sidecar later rather than mutating the path in parsing.
- [ ] **Step 4: Write failing tick-conversion tests.** Cover `10/0.02 -> 500`, `10/0.004 -> 2500`, `0 -> 0`, and rejection of `0.01/0.02` and floating values farther than `1e-9` ticks from an integer.
- [ ] **Step 5: Implement `experiment.hpp/.cpp`.** Use `std::round(duration / tick_seconds)` and reject when `abs(duration - ticks * tick_seconds) > 1e-9`; guard `uint64_t` overflow. Return `0.02` for CPU and `0.004` for CUDA.
- [ ] **Step 6: Add sources/tests to CMake and run targeted tests.**

  Run: `cmake --build --preset windows-msvc --config Release && ctest --preset windows-msvc -R "(runner.*p2|experiment)" --output-on-failure`

  Expected: PASS.

- [ ] **Step 7: Commit.**

  ```powershell
  git add CMakeLists.txt src/app/options.hpp src/app/options.cpp src/app/experiment.hpp src/app/experiment.cpp tests/test_options.cpp tests/test_experiment.cpp
  git commit -m "feat(experiments): add exact-duration CLI contract"
  ```

### Task 2: Deterministic seeded simulation initialization

**Files:**
- Modify: `src/sim/simulation.hpp`
- Modify: `src/sim/simulation.cpp`
- Create: `tests/test_seeded_initialization.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `Simulation(std::size_t, NeighborSearch, std::uint64_t seed = 42U)` and deterministic initialization for every seed.
- Consumes: existing spawn-obstacle filtering and the documented SplitMix64 algorithm.

- [ ] **Step 1: Write failing seed tests.** Capture the current seed-42 coordinates for representative counts before changing implementation; assert the new default and explicit seed 42 match them exactly. Assert equal non-42 seeds match exactly, different seeds differ, every pair remains safely separated, and no spawn is obstacle-blocked.
- [ ] **Step 2: Run the seed tests and verify failure** because `Simulation` has no seed parameter.
- [ ] **Step 3: Implement seed initialization.** First generate the exact legacy valid slots. For seed 42, assign them unchanged. For other seeds, use the existing `detail::SplitMix64` stream to Fisher-Yates permute slot indices and apply bounded XY perturbations (maximum absolute component `0.20 m`), rejecting and redrawing candidates that are blocked or violate a `1.0 m` minimum initial separation. Keep all random work in `reset()`, never `step()`.
- [ ] **Step 4: Run seed, golden, trajectory, crash, and allocation tests.**

  Run: `ctest --preset windows-msvc -R "(seeded|golden|trajectory|crash|allocation)" --output-on-failure`

  Expected: PASS with unchanged seed-42 traces.

- [ ] **Step 5: Commit.**

  ```powershell
  git add CMakeLists.txt src/sim/simulation.hpp src/sim/simulation.cpp tests/test_seeded_initialization.cpp
  git commit -m "feat(sim): add deterministic seeded spawn initialization"
  ```

### Task 3: Scenario lifecycle observation

**Files:**
- Modify: `src/app/scenario.hpp`
- Modify: `src/app/scenario.cpp`
- Modify: `tests/test_scenario.cpp`

**Interfaces:**
- Produces: `ScenarioRunner::step_count()`, `looping()`, and `completion_tolerance()` accessors, all `noexcept`.
- Consumes: existing `steps_`, `loop_`, and the active step's position/altitude tolerance.

- [ ] **Step 1: Write failing lifecycle tests.** Assert `none` has zero steps, `showcase` reports a stable nonzero count, `step_index() < step_count()` while active, and looping/non-looping identity is exposed.
- [ ] **Step 2: Run the scenario tests and verify failure.**
- [ ] **Step 3: Implement read-only accessors.** `completion_tolerance()` returns the active step's nonzero position tolerance, or altitude tolerance for altitude gates, and `0.0F` when no step exists. Do not expose or mutate the internal `Step` type.
- [ ] **Step 4: Run scenario regressions.**

  Run: `ctest --preset windows-msvc -R scenario --output-on-failure`

  Expected: PASS.

- [ ] **Step 5: Commit.**

  ```powershell
  git add src/app/scenario.hpp src/app/scenario.cpp tests/test_scenario.cpp
  git commit -m "feat(scenarios): expose experiment lifecycle state"
  ```

### Task 4: Allocation-free metrics recorder and CSV schema

**Files:**
- Create: `src/control/metrics_recorder.hpp`
- Create: `src/control/metrics_recorder.cpp`
- Create: `tests/test_metrics_recorder.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `MetricsRunIdentity`, `ScenarioLifecycle`, `MetricsRow`, `MetricsRecorder::start()`, `sample(...) noexcept`, `stop()`, `rows_written()`, `dropped()`, `error()`.
- Consumes: `TelemetrySnapshot`, `SwarmState`, `SpatialGridCpu`, `SimulationConfig`, and fixed scenario lifecycle values.

- [ ] **Step 1: Write failing derivation tests.** Use three-drone synthetic states to pin path length, unique crash transitions, outside-to-inside conservative contact transitions, completion time latching, and unavailable completion for looping scenarios.
- [ ] **Step 2: Write failing deadlock tests.** Pin all four predicates and the continuous five-second latch: unfinished non-looping mission, active drone, formation error over tolerance, average speed below `0.10 m/s`, and center motion under `0.25 m`.
- [ ] **Step 3: Write failing queue/writer tests.** Assert header/row ordering, round-trip numeric formatting, `unavailable`, a forced one-slot saturation counter, and deterministic writer-open failure reporting without throwing from `sample()`.
- [ ] **Step 4: Implement fixed data contracts.** `MetricsRow` contains only numeric scalars, fixed enums/flags, and bounded fixed-size character arrays for identity strings. The constructor preallocates previous XYZ/crash buffers, a `SpatialGridCpu` at `0.654 m`, fixed-capacity pair-state storage sized from the grid's candidate bound, and the ring vector.
- [ ] **Step 5: Implement derivation and producer path.** `sample()` updates derived counters, copies one plain `MetricsRow` under a mutex, and notifies the writer. No strings, streams, file calls, vector growth, or exception propagation occur in this method.
- [ ] **Step 6: Implement the writer.** `start()` opens/truncates the file and launches a thread; the thread emits the exact `p2-v1` header and locale-independent rows using `std::to_chars`/bounded buffers. `stop()` drains, flushes, closes, joins, and records a bounded error code/message on every failure path.
- [ ] **Step 7: Add the allocation probe.** Warm `OperationsMonitor` and `MetricsRecorder`, call one monitor update plus `sample()` inside `begin_allocation_probe()` / `end_allocation_probe()`, and assert zero allocations.
- [ ] **Step 8: Run recorder tests and the allocation gate.**

  Run: `ctest --preset windows-msvc -R "(metrics_recorder|allocation)" --output-on-failure`

  Expected: PASS.

- [ ] **Step 9: Commit.**

  ```powershell
  git add CMakeLists.txt src/control/metrics_recorder.hpp src/control/metrics_recorder.cpp tests/test_metrics_recorder.cpp
  git commit -m "feat(metrics): add bounded asynchronous experiment recorder"
  ```

### Task 5: Headless execution, sampling, and metadata manifest

**Files:**
- Create: `src/app/run_metadata.hpp`
- Create: `src/app/run_metadata.cpp`
- Modify: `src/app/main.cpp`
- Create: `tests/test_run_metadata.cpp`
- Create: `tests/check_p2_runner.cmake`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `RunMetadata`, `collect_run_metadata(...)`, `write_run_metadata(...)`, and an end-to-end `drone-sim --sim-duration ... --metrics ...` path.
- Consumes: Tasks 1-4 plus compile definitions for source directory, compiler/CMake/preset/build/system identity.

- [ ] **Step 1: Write failing metadata tests.** Serialize a fixed `RunMetadata` and assert valid JSON with schema, command/config, Git dirty status, hardware/compiler fields, CSV path/schema, final time, row/drop counts, and final status. Assert unavailable probes are explicit strings.
- [ ] **Step 2: Write a failing CTest runner check.** Launch two seed-42 CPU runs and one seed-7 run for `0.10 s`, verify final `state_time == 0.10`, verify the seed-42 CSV files are byte-identical, and verify seed 7 differs.
- [ ] **Step 3: Implement manifest collection/writing.** Reuse `picojson` for escaping/serialization, collect source state and hardware with bounded subprocess/probe helpers outside the control tick, and write the sidecar after the recorder drains. Define compile metadata on `drone-sim` without changing `p1-metadata-v1`.
- [ ] **Step 4: Refactor `main.cpp` around integer ticks.** Build tick target before execution; for CPU construct `Simulation(..., options.seed)`, `ScenarioRunner`, `OperationsMonitor`, and optional `MetricsRecorder`; for CUDA set `SimulationConfig::benchmark_seed`. Record sample boundary `0.0`, scheduled boundaries at the first state at/after each request, and the exact final state once. Keep wall-clock time only for publish throttling, never termination.
- [ ] **Step 5: Enforce failures.** Stop/drain all recorders, write metadata even for writer/drop failures where possible, and return nonzero when rows dropped or writing failed. Keep the current CUDA scripted-scenario prohibition until P3.
- [ ] **Step 6: Run integration and existing runner tests.**

  Run: `ctest --preset windows-msvc -R "(p2_runner|phase7_native_runner|run_metadata)" --output-on-failure`

  Expected: PASS.

- [ ] **Step 7: Commit.**

  ```powershell
  git add CMakeLists.txt src/app/main.cpp src/app/run_metadata.hpp src/app/run_metadata.cpp tests/test_run_metadata.cpp tests/check_p2_runner.cmake
  git commit -m "feat(experiments): wire deterministic runs and manifests"
  ```

### Task 6: Matrix runner and offline aggregation

**Files:**
- Create: `scripts/run_experiments.ps1`
- Create: `paper/tools/aggregate_metrics.py`
- Create: `paper/tools/test_aggregate_metrics.py`
- Create: `tests/check_p2_batch.cmake`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: matrix directories with `index.csv`, per-run logs/CSV/manifests, and a separate long-format `aggregate.csv`.
- Consumes: the Task 5 `drone-sim` CLI and `p2-v1` / `p2-metadata-v1` schemas.

- [ ] **Step 1: Write failing Python aggregation tests.** Feed successful, failed, and unavailable fixtures; assert per-run terminal rows, grouped `count`, `mean`, sample standard deviation, and 95% CI; assert malformed schemas fail; hash raw fixtures before/after and assert no mutation.
- [ ] **Step 2: Implement the standard-library aggregator.** Use `csv`, `json`, `math`, `statistics`, and `argparse`; write a new output path atomically; never modify source files; include failed/unavailable runs with explicit status.
- [ ] **Step 3: Write a failing batch smoke check.** Invoke the PowerShell runner with 3 seeds, 2 counts, one scenario, and CPU backend; require six index rows and six CSV/manifest/log sets.
- [ ] **Step 4: Implement `run_experiments.ps1`.** Use typed array parameters, deterministic sanitized IDs (`backend-<b>_n-<n>_scenario-<s>_seed-<seed>`), one process per cell, explicit absolute paths, separate stdout/stderr, CSV quoting, and a final nonzero exit if any child fails. Defaults remain a short CPU smoke.
- [ ] **Step 5: Register and run tool tests.** Preserve `tests/check_retirement.cmake` because the new Python file is under `paper/tools/`.

  Run: `python paper/tools/test_aggregate_metrics.py && ctest --preset windows-msvc -R "(p2_batch|phase7_retirement_layout)" --output-on-failure`

  Expected: PASS.

- [ ] **Step 6: Commit.**

  ```powershell
  git add CMakeLists.txt scripts/run_experiments.ps1 paper/tools/aggregate_metrics.py paper/tools/test_aggregate_metrics.py tests/check_p2_batch.cmake
  git commit -m "feat(experiments): add matrix runner and aggregation"
  ```

### Task 7: Acceptance sample, evidence, and documentation

**Files:**
- Create: `scripts/p2_acceptance.ps1`
- Create: `docs/evidence/p2-sample/` outputs
- Create: `docs/evidence/p2-experiment-infrastructure.md`
- Modify: `README.md`
- Modify: `docs/cpp-port-notes.md`
- Modify: `docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`

**Interfaces:**
- Produces: one repeatable P2 gate and retained evidence that P3 can cite.
- Consumes: all P2 executables, tests, scripts, schemas, and build presets.

- [ ] **Step 1: Implement `p2_acceptance.ps1`.** Build the selected preset, run targeted P2 tests, execute the 3-seed x 2-count x 1-scenario CPU matrix, validate six successful CSV/manifest pairs and `index.csv`, hash raw CSVs, run aggregation, re-hash raw CSVs, and fail if hashes differ.
- [ ] **Step 2: Run the acceptance gate and retain the compact smoke outputs.**

  Run: `powershell -ExecutionPolicy Bypass -File scripts/p2_acceptance.ps1 -Preset windows-msvc -OutputRoot docs/evidence/p2-sample`

  Expected: exit 0 with six successful cells and unchanged raw hashes.

- [ ] **Step 3: Run the regression matrices.**

  Run: `ctest --preset dev --output-on-failure`

  Run: `ctest --preset windows-msvc --output-on-failure`

  Run: `ctest --preset windows-cuda --output-on-failure`

  Expected: every configured matrix PASS; if a preset is genuinely unavailable, record the exact probe failure rather than claiming it passed.

- [ ] **Step 4: Document usage and evidence.** README documents CLI, schemas, batch examples, and that the smoke sample is plumbing evidence only. The evidence report records commands, toolchain/hardware, deterministic hashes, exact-duration result, row/drop counts, allocation result, aggregation result, and CPU/CUDA regression outcomes.
- [ ] **Step 5: Mark P2 complete only if all exit criteria pass.** Update the roadmap checkbox/status and `cpp-port-notes.md`; leave P3/C5 claims gated.
- [ ] **Step 6: Commit.**

  ```powershell
  git add scripts/p2_acceptance.ps1 docs/evidence/p2-sample docs/evidence/p2-experiment-infrastructure.md README.md docs/cpp-port-notes.md docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md
  git commit -m "test(experiments): record P2 acceptance evidence"
  ```

