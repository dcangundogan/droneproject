# Prompt — Port `paralleldronewithoutgazebo` to a native C++ swarm engine

> Paste the whole of this file as the opening message of a fresh session.
> It is written to be executed, not skimmed.

---

## Mission

Port this Python/CuPy drone-swarm simulator to a native C++20 application. Two
goals, in priority order:

1. **Scalability** — 10,000+ drones at real time (≥30 simulated seconds per
   30 wall seconds) on an RTX 4070 Laptop. Today's implementation is O(N²)
   all-pairs and stalls in the low thousands.
2. **Optimization** — deterministic frame times, no GIL, no per-step
   host↔device round trips, no Python-side marshalling in the hot loop.

The C++ version replaces the Python runtime end to end: engine, scenario
runner, CLI, and WebSocket server all become native. The browser viewer in
`viewer/` (React + Three.js) is **not** ported and must keep working against
the new server without a single line changed.

---

## Read before proposing anything

Do not start writing C++ until you have read these and can restate what each
one does:

| File | Why it matters |
|---|---|
| `paralleldrone/gpu/simulation.py` (2853 lines) | The whole engine. `SimulationConfig`, `GPUPhysicsEngine`, `GPUSensorSimulator`, `GPUSwarmController`, `GPUSwarmSimulation`, plus Numba kernels at the top. This is the specification. |
| `paralleldrone/gpu/cuda_kernels.py` | Existing fused CUDA RawKernels (`swarm_step`, `commit_and_integrate`, `apf_repulsion`). Port these first — they are already correct and already tuned. |
| `paralleldrone/backend.py` | The CPU/GPU dispatch rule and the measured crossover (`GPU_CROSSOVER_N = 500`). The reasoning in its docstring carries over verbatim. |
| `paralleldrone/networking/unified_websocket_server.py` | The wire protocol you must reproduce byte-compatibly. |
| `paralleldrone/gpu/sensors.py`, `paralleldrone/simulation/lightweight_physics.py` | Sensor noise models, secondary physics path. |
| `benchmark/` (`runner.py`, `kernels/`, `workload.py`) | Existing benchmark methodology. Your performance claims must be produced the same way. |
| `tests/` | Current behavioural contract, especially `tests/simulation/test_crash_behavior.py` and `tests/networking/`. |
| `README.md`, `docs/` | Feature inventory. Nothing in the feature list may silently disappear. |

Also skim `raporlar.md` and `benchmark/NOTES.md` for measurements already taken
on this hardware; do not re-derive numbers that are already recorded.

---

## Target architecture

```
src/
  core/          # headers-first, no CUDA, no I/O
    config.hpp           # SimulationConfig, 1:1 with the Python dataclass
    state.hpp            # SoA swarm state: float32, 32B-aligned, x[] y[] z[] …
    backend.hpp          # ISwarmBackend: the one interface both paths implement
  cpu/
    backend_cpu.cpp      # SIMD + thread pool
    spatial_grid_cpu.cpp
  cuda/
    backend_cuda.cu      # ported RawKernels + grid build
    spatial_grid_cuda.cu
  sim/
    physics.cpp          # motor lag, thrust, drag, gravity, Euler @250 Hz
    controller.cpp       # APF: drone-drone + SDF obstacles + target tracking
    sensors.cpp          # GPS / IMU / gyro / baro, with noise
    formations.cpp       # grid, circle, V, column, arrow, helix, rings
    transitions.cpp      # 3-phase transition + greedy assignment
    crash.cpp            # crash physics, battery, health, cascade masking
    simulation.cpp       # orchestration; owns the fixed-step loop
  net/
    ws_server.cpp        # :8767, meta/state/obstacles envelopes, 30 Hz cap
    frame_recorder.cpp   # JSONL replay writer
    json.cpp             # serialization; no allocation in the hot path
  app/
    main.cpp             # CLI, mirrors scripts/run_gpu_simulation.py flags
    scenario.cpp
tests/                   # Catch2 or GoogleTest — pick one, justify it once
bench/                   # native equivalents of benchmark/kernels/
```

### Non-negotiable design rules

- **Structure of Arrays throughout.** No `struct Drone { vec3 pos; … }` array.
  Positions are `float* x, *y, *z` (or a single padded `float4` buffer on the
  CUDA side — measure both, keep the winner, write down which and why).
- **`float32` everywhere in the state.** The Python version is float32; parity
  testing depends on matching precision. Use `double` only for wall-clock
  accumulators.
- **One backend interface, two implementations.** `ISwarmBackend` exposes
  `build_neighbors()`, `compute_control()`, `integrate()`, `read_state()`.
  Backend selection follows `pick_backend()` from `backend.py`, including the
  `DRONE_BACKEND` env override.
- **Zero allocation in the step loop.** All buffers sized at `reset(n)` and
  reused. Assert this with a debug allocation hook in a test.
- **No device→host copies except for publishing.** State leaves the GPU once
  per broadcast (30 Hz), never at physics rate (250 Hz).
- **Fixed timestep preserved exactly**: `physics_dt = 0.004` (250 Hz),
  controller at 50 Hz — the controller runs **once** per 5 physics substeps,
  not inside the inner loop. This ordering is load-bearing; an earlier bug
  where the controller ran at 250 Hz caused D-term blowup.

---

## The scalability work

This is the part that justifies the port. All-pairs is the bottleneck.

Replace both the drone-drone APF loop and the collision-warning scan with a
**uniform spatial grid** sized to the interaction radius:

- Cell size = `max(avoidance_radius, collision_radius * k)` — currently
  `avoidance_radius = 6.0 m`. Only the 27-cell neighbourhood is scanned.
- GPU: counting sort by cell hash (count → prefix sum → scatter), rebuilt every
  control tick. Use CUB for the scan; do not hand-roll it.
- CPU: same layout, parallel bucket fill over the thread pool.
- Keep an `--all-pairs` flag that forces the O(N²) path. Parity tests run
  against it, and the benchmark needs it to show the crossover.

Expect this to be where the correctness bugs live. The APF sum is
order-dependent in floating point, so grid-order and all-pairs-order results
will differ in the last bits — see the parity tolerances below.

**Do not** add multi-GPU, LOD, or out-of-core work. Out of scope.

---

## Behavioural parity — how you prove the port is correct

Before writing engine code, build the parity harness. This is step one of
Phase 1, not an afterthought.

1. Add a Python script `scripts/export_golden_traces.py` that runs the current
   simulator with a fixed RNG seed and dumps, for N ∈ {25, 100, 1000}:
   per-drone position, velocity, target, battery, health, crashed flag at every
   control tick for 20 simulated seconds, as raw `float32` binary + a JSON
   manifest of the config used.
2. Cover these scenarios: takeoff → hover; each of the 7 formations; one
   formation→formation transition; waypoint flight through the default
   obstacle field; an induced crash cascade.
3. The C++ test suite replays the same seeds and compares.

**Tolerances.** State exact numbers, and fail the build when they are exceeded:

- Single physics substep from identical inputs: bitwise-comparable, or
  `|Δ| ≤ 1e-6` absolute.
- 20 s trajectory, same backend ordering: position RMS error `≤ 0.05 m`.
- Grid path vs all-pairs path, same seed: position RMS error `≤ 0.1 m` and
  **no divergence in discrete state** — crashed set, armed set, and formation
  assignment must match exactly.
- Sensor noise: compare distribution moments (mean, std) over 10 s, not
  per-sample values. Reproducing NumPy's RNG bit-for-bit is not a requirement;
  matching the noise model is.

Where the Python has a bug you find while porting: **port the behaviour, log
the bug in `docs/cpp-port-notes.md`, and ask before fixing it.** Silent
"improvements" destroy parity testing.

---

## Protocol compatibility — frozen

`viewer/` and `viewer/e2e/fixtures/short-run.jsonl` must work untouched.

- Port `:8767`, `PROTOCOL_VERSION = 1`, three envelope types: `meta`, `state`,
  `obstacles`. Obstacles re-broadcast only on generation change.
- State broadcast capped at 30 Hz regardless of sim rate.
- FrameRecorder JSONL output stays line-per-envelope, meta first.
- Field names, nesting, and numeric types identical. Verify by diffing a C++
  recording against a Python recording of the same seeded run, key by key.
- Existing `tests/networking/*` become the acceptance spec — port each one.

Pick a small header-only JSON writer or hand-roll the serializer; do not pull
in a heavyweight dependency for this. Serialize from a preallocated buffer.

---

## Build and tooling

- **C++20**, CMake ≥ 3.25, presets in `CMakePresets.json`.
- **Windows/MSVC is the primary target** (that is the dev box); Linux/GCC must
  also build. No POSIX-only assumptions, no MSVC-only pragmas.
- CUDA 12.x, separable compilation off unless you show it is needed. Target
  `sm_89` (Ada, RTX 4070) and `sm_86`; keep the arch list in one CMake variable.
- CPU parallelism: prefer OpenMP for the port, or a small owned thread pool if
  you can show OpenMP is the bottleneck. Do not introduce TBB without asking.
- Dependencies via CPM or vcpkg manifest — pick one, keep the list short:
  test framework, WebSocket library, JSON. Justify each addition in the PR body.
- Builds must be warning-clean at `/W4` and `-Wall -Wextra`. ASan + UBSan
  configuration present and green on the test suite.
- `--all-pairs`, `--backend {cpu,gpu,auto}`, `--headless`, `--drones N`,
  `--duration S`, `--seed S` flags on the runner, matching
  `scripts/run_gpu_simulation.py` where names already exist.

---

## Performance targets and how to report them

Port `benchmark/kernels/` to native equivalents and keep the existing
methodology (warmup, repeat count, per-step timing, same workload generator in
`benchmark/workload.py`). Report median and p99 step time, not just mean.

| N | Backend | Target step time (control tick) |
|---|---|---|
| 25 | CPU | ≤ 0.15 ms |
| 1,000 | CPU or GPU per crossover | ≤ 1.0 ms |
| 10,000 | GPU + grid | ≤ 5.0 ms |
| 10,000 | GPU, all-pairs | recorded for comparison, no target |

Also re-measure `GPU_CROSSOVER_N`. The Python value of 500 exists because of
kernel-launch and marshalling overhead that C++ removes; the native crossover
will be different. Update the constant with the measured value and the
hardware it was measured on.

Every number you report must come with the command that produced it and the
machine it ran on. **Never state a performance figure you have not measured**
— if a phase ships without benchmarks, say so plainly instead of estimating.

---

## Phasing

Land each phase as its own reviewable branch/PR. Do not begin a phase before
the previous one's acceptance criteria are green.

**Phase 0 — Skeleton and harness.** CMake project, test framework, CI-able
build on Windows + Linux, golden-trace exporter in Python, trace loader in
C++. *Accepts when:* an empty test binary builds clean on both toolchains and
loads a golden trace.

**Phase 1 — Physics core, CPU only.** SoA state, motor lag, thrust, drag,
gravity, Euler integration, arm/disarm, battery, health. *Accepts when:*
single-substep parity ≤ 1e-6 against golden traces for N=25 and N=1000.

**Phase 2 — Controller, CPU only, all-pairs.** APF drone-drone repulsion with
approach boost, velocity-profiled kinematic braking with the 0.15 m deadband,
velocity caps. *Accepts when:* 20 s trajectory parity ≤ 0.05 m RMS on
takeoff+hover and waypoint scenarios.

**Phase 3 — Obstacles, formations, transitions, crashes.** SDF sphere /
cylinder / box, tangential term, 0.4 s predictive lookahead, all 7 formations,
3-phase transitions with greedy assignment, crash physics and cascade masking.
*Accepts when:* every ported test in `tests/simulation/` passes and formation
and crash-cascade traces match.

**Phase 4 — CUDA backend.** Port the three RawKernels, add `ISwarmBackend`
dispatch. *Accepts when:* CPU and GPU backends agree within grid-path
tolerances at N ∈ {100, 1000} and the benchmark reproduces the Python GPU
numbers or better.

**Phase 5 — Spatial grid, both backends.** *Accepts when:* the 10,000-drone
target is met and grid-vs-all-pairs parity holds, including exact discrete
state.

**Phase 6 — Native runner, WS server, scenarios.** *Accepts when:* the
unmodified `viewer/` connects and renders a live 10,000-drone run, and a C++
JSONL recording diffs clean against a Python one field-by-field.

**Phase 7 — Retirement.** Remove the Python engine, keep `benchmark/` plotting
and `scripts/export_golden_traces.py` (pinned to the last Python commit for
provenance). Rewrite `README.md` for the native build. *Accepts when:* the
repo builds and runs with no Python in the simulation path.

---

## Working agreement

- **Tests first within each phase.** Write the parity or unit test, watch it
  fail, then implement.
- **One question at a time** when something is ambiguous, and prefer asking
  over guessing on anything touching physics constants or the wire protocol.
- **Never claim a phase is done without running its acceptance check and
  pasting the output.** "Should work" is not an acceptance criterion.
- Keep the Turkish comments' *content* where they explain a physical or tuning
  rationale — translate them to English rather than dropping them. The comment
  blocks in `SimulationConfig` (e.g. why `max_thrust` went 20 N → 40 N, why
  `approach_boost` exists) encode hard-won debugging and must survive the port.
- Commit at each green acceptance criterion, not in one giant drop.
- Do not refactor `viewer/` or the docs pipeline. Out of scope.

---

## Explicitly out of scope

Multi-GPU. Distributed simulation. Neighbour LOD. Replacing the Three.js
viewer. Pygame visualizer reimplementation (`--headless` plus the browser
viewer covers it; confirm before deleting the Python visualizers). ROS or
Gazebo integration of any kind. Changing the control algorithm, the formation
set, or any tuned constant.
