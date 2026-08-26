# P2 Experiment Infrastructure Design

**Date:** 2026-08-26

**Status:** Approved for implementation

**Roadmap phase:** P2 — Experiment infrastructure

## Purpose

P2 turns the existing headless simulator and `OperationsMonitor` into a
reproducible experiment pipeline. A run must produce raw mission-quality data,
a configuration and hardware manifest, and an explicit success or failure
status without introducing file I/O or heap allocation into the simulation
control tick.

This phase does not unify CPU and CUDA flight semantics. That remains P3. P2
must nevertheless keep backend identity in every output and leave a stable
interface that P3 can use for CUDA parity experiments.

## Scope

P2 includes:

- exact simulated-duration execution for `drone-sim`;
- deterministic seed-controlled initialization while preserving seed 42 as the
  legacy initial layout;
- periodic operational metrics and derived mission metrics;
- a bounded, asynchronous CSV writer;
- per-run configuration, source, build, and hardware metadata;
- a PowerShell matrix runner for seed × count × scenario × backend runs;
- an offline aggregation tool under `paper/tools/`;
- unit, allocation, integration, batch-smoke, and regression verification;
- retained P2 sample data and an evidence report.

P2 excludes:

- CUDA closed-loop feature parity;
- new scenarios or controllers;
- figure generation and the full experiment campaign;
- changes to existing CPU golden-trace tolerances;
- publication claims based on P2 smoke data.

## Chosen Architecture

### Dedicated experiment pipeline

`drone-sim` remains the authoritative headless process. It owns the simulation
or backend, scenario runner, operations monitor, metrics recorder, and optional
WebSocket publisher. Experiment data is not routed through protocol-v1 and is
not produced by `swarm-benchmark`; mission-quality metrics and performance
benchmarks remain deliberately separate workloads.

The implementation adds a dedicated `MetricsRecorder` in `src/control/`. It
accepts plain, fixed-size samples composed from `TelemetrySnapshot`,
`SwarmState`, and scenario lifecycle state. The simulation thread computes the
sample and copies it into a preallocated bounded ring. A background thread
formats rows and performs all CSV file I/O.

This design follows the bounded writer pattern of `net::FrameRecorder` but does
not enqueue strings. Keeping formatting off the producer path is necessary for
the zero-allocation control-tick contract.

### Components

`MetricsRecorder` has one responsibility: derive and persist experiment rows.
Its public producer operation is `noexcept` and reports saturation through a
dropped-row counter. It preallocates the row queue, previous-position buffers,
and deadlock-tracking state before the run starts.

`OperationsMonitor` remains the source of center, radius, speed, separation,
formation-error, active-count, and event information. P2 does not duplicate
these formulas or change their existing behavior.

`ScenarioRunner` exposes read-only lifecycle information needed by the
recorder: current step, total step count, and completion state. It does not
perform recording or file I/O.

`drone-sim` owns cadence and failure policy. It starts the recorder before the
first tick, samples at scheduled simulation-time boundaries, stops and drains
the writer after the final tick, writes the run manifest, and exits nonzero if
metric rows were dropped or the writer failed.

`scripts/run_experiments.ps1` launches a separate process for every matrix cell
so seeds are process-independent runs. It creates collision-free run names,
retains stdout/stderr logs, and writes an `index.csv` that points to raw metrics
and manifests.

`paper/tools/aggregate_metrics.py` reads raw run outputs and creates a separate
long-format aggregate CSV. It never rewrites or cleans raw files in place. No
new Python file is added under `scripts/`, preserving the retirement gate.

## Command-Line Contract

The headless runner adds:

- `--sim-duration SECONDS`: exact simulated duration;
- `--duration SECONDS`: retained as a compatibility alias;
- `--metrics PATH`: raw metrics CSV path;
- `--metrics-period SECONDS`: scheduled sampling period, default `0.25`;
- `--metadata PATH`: optional manifest override; otherwise
  `<metrics-path>.metadata.json`;
- `--seed SEED`: deterministic initialization seed, default `42`.

Supplying both duration spellings with different values is an error. A positive
duration must be representable as a whole number of the selected execution
path's fixed ticks. The runner rejects a non-representable value instead of
overshooting it silently. A zero duration retains the existing run-until-stop
behavior.

Metrics output is supported only when a positive simulated duration is given.
This prevents an unattended experiment from creating an unbounded output file.

## Time and Sampling Semantics

CPU `Simulation::step()` advances exactly `0.02` simulated seconds. The
pre-parity CUDA backend path advances `0.004` simulated seconds. The runner
derives an integer tick target before execution and terminates when that target
is reached. The acceptance value `--sim-duration 10` therefore ends at exactly
`10.0` simulated seconds.

The default metrics period of `0.25` seconds does not align with the CPU control
tick. Each row consequently records both:

- `sample_time`: the requested cadence boundary (`0.00`, `0.25`, `0.50`, ...);
- `state_time`: the first actual fixed-tick state at or after that boundary.

This avoids inventing interpolated state while keeping a stable requested
cadence. The final state is always recorded once, even when it does not coincide
with a scheduled boundary. Duplicate timestamps are not written.

## Seed Semantics

Seed 42 is the compatibility seed and produces the existing unmodified spawn
layout, preserving current default behavior and golden tests. Other seeds use a
documented SplitMix64 stream to deterministically permute drone-to-slot
assignment and apply a small bounded horizontal spawn perturbation. The bound
stays well below the six-metre legacy grid spacing and is checked against spawn
obstacles, so seed variation cannot create an initial collision.

The seed affects initialization only. It does not add process-time or
wall-clock randomness. Equal configuration and seed must therefore produce
byte-identical raw CSV after excluding manifest fields that are intentionally
run-specific. Different non-42 seeds must produce observably different initial
states.

## Raw Metrics Schema

The stable schema version is `p2-v1`. Each CSV begins with one header and rows
in increasing `sample_time` order. Numeric output uses locale-independent
round-trip-safe formatting.

Each row contains:

- schema version, run identity, seed, backend, neighbor search, drone count,
  and scenario;
- `sample_time` and `state_time`;
- active and total drone count;
- swarm center X/Y/Z and radius;
- average altitude and average speed;
- minimum separation plus its exact/limited flag;
- average formation error and separation-warning pair count;
- cumulative crash count;
- cumulative conservative contact count using the documented `0.654 m`
  geometry-derived threshold, kept distinct from the legacy `0.3 m` crash
  trigger;
- total and per-drone mean path length;
- scenario step and total step count;
- completion status and completion time;
- deadlock state.

Unavailable values use explicit status fields or the literal `unavailable`;
they are never fabricated as zero.

## Derived Metric Definitions

Path length is the sum of Euclidean displacement between consecutive sampled
states for each drone. Crashed drones retain their accumulated value and add no
distance while stationary. Both total path length and the mean over total
drones are exported.

Cumulative crashes count unique transitions from not-crashed to crashed.

Cumulative conservative contacts count unique drone pairs that cross from
outside to inside the `0.654 m` geometry-derived threshold. It is a diagnostic
contact proxy, not the simulation's crash definition. A preallocated spatial
grid and preallocated pair-state storage prevent all-pairs allocation in the
producer path.

Completion time is the first state time at which a non-looping scenario reports
finished. Looping scenarios report completion as unavailable.

Deadlock is true when all of the following hold continuously for five simulated
seconds:

- a non-looping scenario is unfinished;
- at least one drone is active;
- average formation error remains above the active completion tolerance;
- average speed remains below `0.10 m/s`;
- swarm-center displacement over the window remains below `0.25 m`.

The row records the latched deadlock state. Thresholds are constants covered by
tests and repeated in the evidence report.

## Queue and Failure Semantics

The metrics queue is a fixed-capacity ring of plain row structures. Producer
work consists of bounded numeric computation, one mutex-protected copy, and a
condition-variable notification. It performs no file operation and no dynamic
allocation after construction.

If the queue is full, the row is rejected and the dropped count increments. If
the writer encounters an open, format, write, flush, or close failure, it stores
a bounded error code/message. At shutdown, any dropped row or writer error
causes `drone-sim` to exit nonzero. The run remains on disk for diagnosis but is
marked failed in the batch index. Evidence tooling never treats a partial file
as a successful run.

## Manifest

Every metrics CSV has one JSON metadata sidecar with schema
`p2-metadata-v1`. It records:

- exact command line and resolved run configuration;
- UTC start timestamp;
- Git commit and full dirty-worktree status;
- OS and CPU model;
- logical core count;
- GPU model, CUDA toolkit, and driver when available;
- compiler, CMake, preset, and build type;
- raw CSV path, schema, final simulated time, row count, dropped count, and
  final run status.

Probe failures are written as `unavailable` and do not erase other metadata.
The manifest logic may share concepts with the P1 benchmark metadata but must
not weaken or silently change the existing `p1-metadata-v1` schema.

## Batch Runner and Aggregation

`run_experiments.ps1` accepts arrays for seeds, drone counts, scenarios, and
backends, plus executable path, simulated duration, metrics period, neighbor
search, and output root. Defaults form a short CPU smoke rather than a
publication campaign. Each matrix cell receives a deterministic run ID and its
own directory.

The batch index records run ID, configuration, process exit code, status,
metrics path, manifest path, stdout path, and stderr path. The script exits
nonzero when any cell fails but preserves successful and failed cells.

The offline aggregator validates schemas and successful manifests, then writes
one separate aggregate CSV with per-run terminal metrics and grouped count,
mean, sample standard deviation, and 95% confidence interval fields. It reports
failed and unavailable runs rather than dropping them silently.

## Testing Strategy

Implementation proceeds test-first.

Unit tests cover CLI aliases and conflicts, tick-aligned duration validation,
seed compatibility and variation, raw schema formatting, path length, crash and
contact transition counting, completion, deadlock thresholds, queue ordering,
saturation, and writer failures.

An allocation probe warms the monitor and recorder, then verifies that one
monitor-update-plus-enqueue operation performs zero heap allocations.

Integration tests cover exact ten-second termination, a final row at ten
seconds, byte-identical same-seed raw results, and distinct non-42 seeded
initialization.

The P2 acceptance script runs a 3-seed × 2-count × 1-scenario CPU smoke matrix,
validates six CSV/manifest pairs and the index, runs aggregation, and checks that
raw files remain unchanged. The resulting sample is plumbing evidence, not a
publication result.

Regression verification includes targeted P2 tests, the complete developer
matrix, the Windows CPU-only matrix, and the Windows CUDA matrix. Existing P1
benchmark modes and CPU golden-trace tolerances must remain unchanged.

## Deliverables

- `src/control/metrics_recorder.hpp` and `.cpp`;
- headless runner, options, simulation seed, and scenario lifecycle wiring;
- manifest support for experiment runs;
- `scripts/run_experiments.ps1`;
- `paper/tools/aggregate_metrics.py`;
- P2 unit and integration tests;
- `scripts/p2_acceptance.ps1`;
- retained sample data and `docs/evidence/p2-experiment-infrastructure.md`;
- README usage and schema documentation.

P2 is complete only when the acceptance script passes and both CPU and CUDA
regression matrices are green. P3 may then use this pipeline for its parity
gate.
