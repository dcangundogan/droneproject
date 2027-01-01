<div align="center">

# Paralleldrone Native

**A native C++20 drone-swarm simulator with CPU/CUDA backends, an OpenGL renderer, and an operational Ground Control Station.**

`C++20` · `CUDA` · `OpenGL 4.5` · `Dear ImGui` · `CMake`

<img src="docs/evidence/r11-high-art-cuda-2000.png" alt="Paralleldrone Native rendering 2,000 drones with the R11 High quality preset" width="100%">

<sub>R11 High preset · 2,000 CUDA drones · native renderer and telemetry HUD</sub>

</div>

## Overview

Paralleldrone Native is the completed native port of a drone-swarm simulator.
The fixed-step engine, CPU and CUDA backends, spatial-neighbor search, scenario
runner, WebSocket publisher, recorder, renderer, editor, and Ground Control
Station all run in C++. Neither `drone-sim` nor `drone-view` loads Python.

| | Current state |
|---|---|
| Simulation | Float32 Structure-of-Arrays, 50 Hz control, five 4 ms physics substeps |
| Backends | One authoritative `Simulation` on both backends; the backend selects host or CUDA `ISwarmBackend` integration. `--backend auto` retains a legacy simplified-backend dispatch threshold at N=1,250; crossing it changes execution semantics and is not end-to-end parity |
| Renderer | OpenGL 4.5, CUDA–GL zero-copy packing, three LODs, shadows, MSAA, atmosphere |
| Operations | Groups, commands, missions, tactical map, telemetry, events, command replay |
| Environments | Hot-swappable packs plus live terrain, visual, and collision editing |
| Project status | Simulation phases 0–7, renderer phases R0–R11, and paper phase P2 complete |
| Latest validation | See [docs/reproduce.md](docs/reproduce.md) §3 |
| Licensing | Apache-2.0 for project code ([LICENSE](LICENSE), [NOTICE](NOTICE)); `assets/` provenance is unresolved ([inventory](docs/asset-licenses.md)) |

## Highlights

- **Scalable native simulation** — a uniform spatial grid is the production
  neighbor search; deterministic `O(N²)` all-pairs remains available as a
  reference path.
- **Device-resident CUDA rendering** — CUDA compacts visible LOD instances into
  OpenGL buffers and indirect draw commands without full-state host readback.
- **Operational GCS** — target all drones, groups, the current selection, or one
  drone; issue gated flight commands; plan waypoint missions; inspect real
  telemetry and bounded events.
- **Production renderer** — real GLB/HDR assets, mipmapped terrain, PCF shadows,
  runtime MSAA, stable far-drone billboards, material variation, windows,
  ground contact, and aerial perspective.
- **Live environment workflow** — asynchronously switch validated packs or edit
  obstacle transforms, visuals, hitboxes, and terrain with 50-step undo/redo.
- **Reproducible evidence** — scripted cameras, PNG capture, stage-level CSV
  profiling, parity fixtures, and phase-specific acceptance gates.

## Architecture

`LiveSource` constructs one authoritative `Simulation` for both backends. The
backend selects how state is integrated — the CPU path or the CUDA
`ISwarmBackend` — while obstacle avoidance, formations, waypoint missions,
crash detection and the gated GCS command lifecycle run through the same
`Simulation` in both cases. Rendering picks between `current()` and
`device_state()`; execution does not fork.

```mermaid
flowchart TB
    CLI["drone-sim / drone-view --live"] --> SIM["Simulation (authoritative, both backends)"]
    GCS["Ground Control Station"] --> CQ["Bounded command queue"]
    CQ --> SIM

    SIM --> CTRL["APF controller, obstacle SDF, formations, missions, crash detection"]
    CTRL --> SEL{"--backend"}

    SEL -->|cpu| PHY["5 x 4 ms physics substeps per 20 ms control tick"]
    PHY --> HOST["Host FrameView"]
    HOST --> R["OpenGL renderer"]

    SEL -->|gpu| BK["ISwarmBackend"]
    BK --> KRN["CUDA kernels: neighbors, control, integrate at a 4 ms cadence"]
    KRN --> DEV["Device-resident state"]
    DEV --> ZC["CUDA-OpenGL zero-copy LOD packing and indirect draws"]
    ZC --> R

    SIM --> P["Protocol-v1 WebSocket / JSONL"]
    P --> V["Browser viewer or replay"]
```

What the backend selection means today:

- **Shared model.** `Simulation` owns authoritative state on both backends.
  Obstacle avoidance, formations and transitions, waypoint missions, crash
  detection, and the gated GCS command lifecycle all live here. UI commands
  enter through the same bounded queue used by scripted missions and
  command-sidecar replay; the renderer never writes drone position or velocity
  directly.
- **Integration and rendering.** The CPU path integrates on the host and
  renders from a host `FrameView`. The CUDA path runs neighbor search, control,
  and integration through `ISwarmBackend` on the device and feeds the zero-copy
  render path directly.

Numerical parity between the two integration paths is not yet gated. CPU and
CUDA runs remain **separate experiments** for reporting purposes until the
CUDA-parity work in
[the roadmap](docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md)
lands.

## Requirements

| Requirement | Notes |
|---|---|
| CMake 3.25+ | Presets are provided in `CMakePresets.json` |
| C++20 compiler | Visual Studio 2022 on Windows or GCC on Linux |
| Ninja | Used by `dev`, `linux-gcc`, and `sanitizers` presets |
| Git LFS | Required for terrain, sky, drone, and obstacle assets |
| OpenGL 4.5 | Required by `drone-view` |
| CUDA Toolkit 12.9 | Optional; required by the checked-in `windows-cuda` preset |

Dependencies are pinned and fetched through CPM. CUDA builds target SM 8.6 and
8.9 by default. CPU-only builds have no CUDA runtime dependency.

## Quick start

Fetch the repository assets after cloning:

```powershell
git lfs install
git lfs pull
```

### Developer build

```powershell
cmake --preset dev
cmake --build --preset dev
ctest --preset dev --output-on-failure
```

### Windows CUDA release build

```powershell
cmake --fresh --preset windows-cuda
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

Other checked-in presets cover CPU-only MSVC release, Linux/GCC release, and
ASan+UBSan. List them with `cmake --list-presets` and `ctest --list-presets`.

## Run

### Native live renderer

Run 2,000 drones on CUDA with the R11 High quality preset:

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend gpu --drones 2000 `
  --quality high --camera orbit
```

Press `G` to open the Ground Control Station. Inspection, telemetry, selection,
groups, timing, mission planning, history, and state-changing flight commands
are available on both backends.

### Headless simulation and WebSocket

Run a ten-second CPU simulation:

```powershell
.\out\build\windows-cuda\Release\drone-sim.exe `
  --backend cpu --headless --drones 25 --duration 10
```

Publish 10,000 CUDA drones over protocol-v1:

```powershell
.\out\build\windows-cuda\Release\drone-sim.exe `
  --backend gpu --headless --drones 10000 --duration 30 --websocket
```

The server listens on `ws://127.0.0.1:8767`. It publishes full swarm state and
the scenario's obstacle geometry with no authentication or transport security,
so binding it beyond loopback exposes both — pass `--websocket-host <address>`
only on a network where that is acceptable. Add
`--record .\out\state.jsonl` to retain the published stream. Available scripted
CPU scenarios include `demo`, `patrol`, `survey`, `orbit`, `showcase`, and
`arrow_dance`.

### Reproducible experiments

P2 adds deterministic, exact-simulated-time experiment recording. Positive
durations must be whole backend ticks: 0.02 s on CPU and 0.004 s on the current
pre-parity CUDA path. Seed 42 preserves the legacy initial layout; other seeds
produce deterministic, safely separated layouts.

```powershell
.\out\build\windows-msvc\Release\drone-sim.exe `
  --backend cpu --headless --drones 500 --seed 7 `
  --sim-duration 60 --metrics .\out\run.csv --metrics-period 0.25
```

The raw CSV schema is `p2-v1`. Every row carries run identity, requested sample
and actual state time, swarm geometry and speed, separation status, formation
error, warning/crash/contact counters, path length, scenario lifecycle,
completion time, and deadlock state. A neighboring `*.metadata.json` file uses
`p2-metadata-v1` and records the exact command/configuration, UTC start, Git
revision/status, OS/CPU/GPU/CUDA probes, compiler/CMake/preset/build identity,
raw schema/path, final simulated time, rows, drops, and run status.

Run a parameter matrix and aggregate its terminal metrics without modifying the
raw files:

```powershell
.\scripts\run_experiments.ps1 `
  -Executable .\out\build\windows-msvc\Release\drone-sim.exe `
  -Seeds 42,43,44 -DroneCounts 100,500 -Scenarios patrol `
  -Backends cpu -SimDuration 60 -OutputRoot .\out\experiments

python .\paper\tools\aggregate_metrics.py `
  --index .\out\experiments\index.csv `
  --output .\out\experiments\aggregate.csv
```

`scripts/p2_acceptance.ps1` builds, tests, runs a compact six-cell matrix,
validates exact final times and zero drops, and proves aggregation leaves raw
SHA-256 hashes unchanged. The retained `docs/evidence/p2-sample` matrix is
plumbing evidence only; it is not a publication dataset or a P3 CUDA-parity
claim.

### Replay, capture, and profiling

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --replay .\out\state.jsonl --loop --camera path:orbit `
  --frames 1800 --profile .\out\profile.csv `
  --screenshot .\out\frame.png
```

Use `--camera path:orbit` or `fixed:viewer-default` for deterministic visual
checks. `--vsync off` measures renderer capacity independently of presentation
jitter. Run either executable with `--help` for its complete CLI.

### GCS command recording

Accepted live commands can be recorded and replayed through the normal
gated command queue without changing protocol-v1 recordings:

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend cpu --drones 100 `
  --command-record .\out\commands.jsonl

.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend cpu --drones 100 `
  --command-replay .\out\commands.jsonl
```

## Renderer controls

| Input | Action |
|---|---|
| Left drag | Orbit camera |
| Middle drag or Shift + left drag | Pan |
| Mouse wheel | Proportional zoom |
| `F` | Focus selected drone |
| `R` | Reset orbit pose |
| `G` | Toggle Ground Control Station |
| `F1` | Toggle controls panel |
| `F3` | Toggle performance HUD |
| Arrow keys / Page Up / Page Down | Navigate drone list |
| `W`, `E`, `R` in editor | Translate, rotate, scale |
| Escape | Collapse drone list |

ImGui panels and the environment gizmo always have input priority over the 3D
camera. Mouse picking is framebuffer-scale aware.

### Quality presets

The Render Settings panel exposes one unified preset. Scripted runs use
`--quality low|medium|high|ultra`; an explicit `--msaa` remains available as a
compatibility override.

| Preset | MSAA | PCF | Anisotropy | Art treatment |
|---|---:|---:|---:|---|
| Low | 2x | 3x3 | 8x | Exact R7 rendering contract |
| Medium | 2x | 3x3 | 8x | Terrain/material variation and light atmosphere |
| High | 4x | 3x3 | 12x | Full R11 terrain, building, contact, and aerial perspective |
| Ultra | 8x | 5x5 | 16x | Strongest filtering, atmosphere, and shadow sampling |

The Low preset is verified byte-for-byte against the legacy R7 debug capture:
one fixed-camera single-frame `--debug` render produces the same SHA-256 under
`--msaa 2` and under `--quality low`. This is a rendering-determinism property
of one preset and says nothing about simulation determinism.

## Ground Control Station

The native GCS provides:

- all/group/selection/single-drone targeting and group management;
- takeoff, land, hold, move, altitude, speed, return-home, and formation
  commands through a bounded lifecycle queue;
- a top-down tactical map with pan, zoom, GPU picking, obstacle footprints,
  group/selection colours, planned paths, and editable waypoint missions;
- 4 Hz real-state telemetry for active count, altitude, speed, swarm centre and
  radius, minimum separation, formation error, and warnings;
- a bounded, aggregated event stream for crashes, transitions, gates,
  failures/timeouts, and separation violations.

At 2,000 drones, telemetry aggregation is independently profiled and remains
below its 1 ms acceptance budget.

## Environment packs and editor

Environment packs live at `assets/environments/<id>/pack.json`. Start with
`--environment default|meadow|dusk`, or switch from Render Settings. Packs are
validated on a worker and committed at a frame boundary while the previous
scene remains renderable.

The Environment Editor supports GPU picking, ImGuizmo transforms, placement and
deletion, independent visual/collision editing, hitbox overlays, terrain
parameters, save/save-as, and 50-operation undo/redo. Edits travel through the
simulation's normal obstacle update path, so drones react immediately.

## Validation

Run the complete R11 gate from Windows PowerShell 5.1 or newer:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r11_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

Renderer phase R11 is complete. The gate proves that the Low preset reproduces
the R7 rendering contract exactly, terrain height sampling and obstacle
geometry/collisions remain unchanged, the real Low and High OpenGL paths render,
and High stays within 15% of the committed R10 frame-p99 baseline.

| Latest R11 evidence | Result |
|---|---:|
| Developer matrix | 171/171 passed |
| CUDA matrix | 176/176 passed |
| High frame p99 | 1.0175 ms |
| R10 baseline | 0.8966 ms |
| Regression | 13.48% — within the 15% limit |
| Dropped frames in retained profile | 0 |

See the [R11 acceptance report](docs/evidence/r11-acceptance.md),
[retained profile](docs/evidence/r11-high-cuda-2000.csv), and
[complete port notes](docs/cpp-port-notes.md). Historical phase scripts remain
under `scripts/`, including the R1 side-by-side visual check.

The table above is the 2026-08-19 measurement. On a re-run of the gate on
2026-08-22 the R11 **contract** checks passed unchanged, but the frame-p99
budget missed at 1.1484 ms against the 1.0311 ms limit. A controlled A/B run
showed the same miss with unmodified sources, so it is host-side measurement
jitter on a busy machine rather than a code regression. Details and the A/B
data are in [the P0 evidence note](docs/evidence/p0-publication-hygiene.md).
This is one of the reasons the benchmark methodology is being reworked.

### What the simulation is verified against

The simulation is **numerically verified against a pinned Python reference**
using explicit component and trajectory tolerances — `tests/test_phase3_trajectory.cpp`
gates position RMS at 0.05 m and requires exact agreement on the discrete
`armed` and `crashed` flags. This is **port correctness, not physical
validation**: no comparison against flight data or an accepted external
reference exists.

Two narrower properties genuinely are byte-for-byte, and neither generalizes to
the simulation as a whole:

- Benchmark **workload initialization** reproduces the NumPy PCG64
  `default_rng(42)` stream exactly (`tests/test_spatial_grid.cpp`).
- The Low quality preset produces a **rendered frame** whose SHA-256 matches the
  legacy R7 debug capture (`docs/evidence/r11-acceptance.md`).

There is no bit-exact claim over golden trajectory traces. Claim wording,
status, and evidence for every publication claim are tracked in
[the claims ledger](docs/paper-claims.md).

## Known limitations

These are real gaps, stated here so nothing in this repository reads as more
than it is.

| Area | Status |
|---|---|
| CPU/CUDA numerical parity | Ungated. Both backends run the same `Simulation` and the same command lifecycle, but the two integration paths are not yet held to a numerical-agreement gate, so CPU and CUDA runs are not interchangeable as evidence. |
| Heading (`yaw`) | Declared in `SwarmState` but never assigned by any simulation, backend, or control path. Reported as unavailable in the HUD; not a measurement. |
| `health` | Same — never assigned. Reported as unavailable. |
| Sensors and estimation | Not modelled. The controller consumes exact state, so results carry no measurement noise, quantization, or estimation delay, and are optimistic. |
| Flight model | A reduced-order translational model with motor lag, quadratic drag, and a thrust-tilt approximation. All four motors receive the same command; there is no torque, inertia tensor, or rigid-body attitude dynamics. Not a high-fidelity 6-DoF quadrotor model. |
| Motor command | The normalised motor command is the square root of the thrust demand, matching the quadratic thrust model. Earlier revisions used the demand directly, so vehicles hovered about 3.18 m below their commanded altitude. Committed evidence under `docs/evidence/` predates the correction and has not been re-measured. |
| Battery | Constant linear drain, independent of thrust, speed, and mass. No energy, endurance, or range conclusion can be drawn from it. |
| Collision statistics | Governed by a 0.3 m centre-to-centre legacy trigger that undercounts geometry-derived contacts. See [the collision model](docs/collision-model.md). |
| `gpu_crossover_n = 1250` | A legacy dispatch threshold derived from the simplified backend microbenchmark. It is not an end-to-end crossover; automatic selection changes execution semantics while CPU/CUDA numerical parity remains ungated. It is unchanged pending new comparable backend-mode evidence. |
| Real-time factor | P1 computes RTF separately for backend and end-to-end modes as simulated seconds divided by measured wall seconds. No broad "real-time up to N agents" claim follows from the smoke runs. |
| Asset provenance | Unresolved for every file in `assets/`. See [the asset inventory](docs/asset-licenses.md). |
| Communication model | None. Single process, central controller, shared memory; no latency, loss, bandwidth, range, or topology. |

## Licensing, citation, and data

- **Code license:** Apache-2.0 — [LICENSE](LICENSE). The scope of the grant,
  and what it deliberately does not cover, is in [NOTICE](NOTICE).
- **Citation:** [CITATION.cff](CITATION.cff).
- **Assets and dependencies:** [docs/asset-licenses.md](docs/asset-licenses.md).
  No asset in `assets/` has established redistribution or publication rights,
  so none of them may appear in a published figure as-is.
- **Evidence and raw data:** retained acceptance reports, profiles, and CSVs
  live under [docs/evidence/](docs/evidence).
- **Claim traceability:** [docs/paper-claims.md](docs/paper-claims.md).

## Benchmark

`swarm-benchmark` is built by CPU-only and CUDA presets and exposes two
deliberately different measurement modes:

- `backend` runs one simplified `ISwarmBackend` workload step:
  `build_neighbors`, `compute_control(0.02)`, and `integrate(0.02)`. CPU and
  CUDA execute the same workload. It advances 0.02 simulated seconds but is
  **not** equivalent to `Simulation::step()`.
- `end-to-end` calls the real CPU `Simulation::step()`, including one 0.02 s
  control tick and five 0.004 s `PhysicsEngine` substeps. CUDA end-to-end is
  explicitly `not_available` until the P3 semantic-parity gate passes.

Example CPU-only measurements:

```powershell
.\out\build\dev\swarm-benchmark.exe `
  --mode backend --backend cpu --search all `
  --drones 100,1000 --samples 100 --warmup 10 --repeats 3 --seed 42 `
  --csv .\out\benchmark-backend.csv

.\out\build\dev\swarm-benchmark.exe `
  --mode end-to-end --backend cpu --search grid `
  --drones 100,1000 --samples 100 --warmup 10 --repeats 3 --seed 42 `
  --csv .\out\benchmark-end-to-end.csv
```

Each repeat reconstructs the complete measured workload, then records mean,
median, R-7 p95/p99, sample standard deviation, minimum, maximum, and RTF.
These are reconstructed in-process repeats, not process-independent
experiments. CSV schema `p1-v1` retains every repeat plus an aggregate row.
Supplying `--csv` also writes a `p1-metadata-v1` JSON sidecar unless
`--metadata` selects another path; unavailable fields are written explicitly.

Plot either the new schema or a historical five-column CSV:

```powershell
python .\benchmark\plot_results.py .\out\benchmark-backend.csv `
  --output .\out\benchmark-backend.png
```

The plot labels `backend` and `end-to-end` as distinct series. Python is used
only for optional offline plotting, not benchmark execution. The retained
N=1,250 automatic-selection value came from the historical simplified backend
microbenchmark; it is not an end-to-end crossover and was not changed by P1.

## Repository layout

```text
assets/       Git LFS-backed drone, terrain, sky, and environment assets
bench/        Native CPU/CUDA benchmark
benchmark/    Optional plotting post-processing
docs/         Port notes and retained acceptance evidence
scripts/      Acceptance, provenance, and comparison tools
src/app/      CLI applications and scenario runner
src/control/  Commands, groups, missions, telemetry, events, and sidecars
src/core/     Backend contract and Structure-of-Arrays state
src/cpu/      CPU/OpenMP backend
src/cuda/     CUDA backend and CUDA–OpenGL packing
src/net/      Protocol-v1, WebSocket server, and recorder
src/render/   Native renderer, HUD/GCS, environments, editor, and replay/live sources
src/sim/      Controller, fixed-step simulation, collisions, and spatial grid
tests/        Unit, parity, protocol, renderer, editor, CUDA, and retirement tests
```

## Design notes

- OpenGL is intentional: this renderer is a small number of instanced draws,
  where Vulkan's additional setup and synchronization surface would not improve
  useful throughput.
- Protocol-v1 remains backward compatible. Operator commands use a separate,
  versioned JSONL sidecar rather than weakening the hardened replay decoder.
- Golden-trace fixtures retain provenance from the retired Python oracle. The
  reproduction workflow and pinned oracle commit are documented in
  [the port notes](docs/cpp-port-notes.md).
- The browser viewer remains a separate project. Use
  `scripts/r4_sync_browser.ps1` to point it at this repository's pack tree
  without copying assets.
