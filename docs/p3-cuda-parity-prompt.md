# Prompt — P3: CPU/CUDA feature parity (Days 4–5)

> Paste this whole file as the opening message of a fresh session.
> Companion to `docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`
> (§ P3). That roadmap wins any conflict with this prompt.

---

## Where the project stands

Repository: `droneproject`, branch `main`, clean tree at `92d82ef`
(“Merge branch 'p2-experiment-infrastructure'”). No git tags exist yet, and
none may be created during P3.

Seven-day MDPI *Drones* sprint status:

| Day | Phase | State | Acceptance record |
|---|---|---|---|
| 1 | P0 publication hygiene | done | `docs/evidence/p0-publication-hygiene.md` |
| 2 | P1 measurement integrity | done | `docs/evidence/p1-measurement-integrity.md` |
| 3 | P2 experiment infrastructure | done | `docs/evidence/p2-experiment-infrastructure.md` |
| **4–5** | **P3 CPU/CUDA parity** | **this task** | to be written: `docs/evidence/p3-cuda-parity.md` |
| 5–6 | P4 ablation + campaign | not started | — |
| 1–7 | P5 manuscript | partial | — |

**Read before writing any code:**
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md` (all of it, but
especially “Locked accuracy rules” and “P3”), `docs/paper-claims.md` (claim
C5), `docs/evidence/p2-experiment-infrastructure.md`, `docs/collision-model.md`.

---

## Mission

Today the project contains **two different simulations wearing one name**. P3
makes the CPU and CUDA paths execute the *same model*, so that a single
experiment matrix can be run on either backend and the results compared.

P3 is a **gate**, not a feature. Its output is a GO/NO-GO decision backed by
evidence. Writing code that “looks parallel” without a passing tolerance-gated
comparison is a failure of this task, not a partial success.

### Why it blocks the paper

`docs/paper-claims.md` marks C5 — *closed-loop CUDA/GCS control of 10,000
agents* — as **P3-gated**, and prohibits it from the manuscript until this gate
passes. The paper’s headline positioning (“GPU-accelerated closed-loop
platform”) exists only on the GO branch. On the NO-GO branch the manuscript must
describe CPU closed-loop execution and the CUDA kinematic/renderer-scale path as
two separate experiments. Both branches are acceptable outcomes. **A fabricated
GO is not.**

---

## The gap, already located — do not rediscover it

These are verified facts about the current tree. Confirm them, then work from
them.

### 1. The CUDA path never constructs a `Simulation`

`src/render/live/source.cpp:19-27` — on `BackendKind::cpu_parallel` the
constructor builds a `Simulation` and calls `takeoff` / `set_waypoint`. On
`BackendKind::cuda` it builds only an `ISwarmBackend` via `make_backend`.
Everything downstream branches on `simulation_ != nullptr`:

| Line | Behaviour when `simulation_ == nullptr` (CUDA) |
|---|---|
| `:40-57` | Steps the raw backend triple (`build_neighbors` / `compute_control` / `integrate`) instead of `command_center_.tick()` + `Simulation::step()` |
| `:71-74` | `current()` returns an empty `FrameView` in CUDA mode |
| `:103-112` | `set_obstacles` is a no-op — the CUDA backend never receives obstacles |
| `:138`, `:150`, `:213`, `:251` | `commands_available()` gates every GCS command off |
| `:185-186` | `transition_phase()` reports `0` — no formations, no transitions |

### 2. The CUDA control kernel is a different algorithm

`src/cuda/kernels.hpp` exposes `SwarmStepParameters` — separation / cohesion /
alignment weights and **one global `target_x/y/z`**. That is a Reynolds-style
boids step. `ControllerCpu` (`src/sim/controller.cpp`) is an APF controller with
per-drone targets, per-drone speed limits, obstacle SDF lookahead, a tangential
escape term, closing-rate-weighted repulsion and penetration evacuation.

`launch_apf_repulsion` exists but is a separate entry point, not the control
path used by `compute_control`. Parity therefore requires porting the *CPU
controller’s formulas*, not tuning the existing kernel’s constants.

### 3. Missing device-side state and inputs

The CUDA backend has no equivalent of: per-drone target buffers
(`offset_*`/`phase2_*`/`final_*` and `transition_layer_` in
`src/sim/simulation.hpp`), `speed_limit_`, `home_*`, obstacle arrays,
`cruise_altitudes_`, or `armed`/`crashed` transitions.

### 4. Crash detection is a `Simulation` member

`src/sim/crash.cpp` implements `Simulation::detect_crashes()` — pairwise
`collision_radius` (0.3 m, see `docs/collision-model.md`) plus obstacle SDF
penetration, with symmetric cascade masking (a wreck/live pair is ignored; two
live drones enter the crash set together). There is no device-side counterpart.
**The cascade-masking semantics are part of the parity contract**, not an
implementation detail.

### 5. `CommandCenter` is hard-wired to `Simulation`

`src/control/command_center.hpp` declares `void tick(Simulation&, double)` and
`execute(Simulation&, …)`. Every command type maps to a `Simulation` method.
This is the direct dependence the roadmap requires you to replace with a
backend-independent surface.

### 6. Host vs device views

`core/backend.hpp` defines `DeviceSwarmView` (raw device pointers, opaque
without `DRONE_HAS_CUDA`) and the optional async readback trio
(`begin_state_readback` / `state_readback_ready` / `finish_state_readback`).
`FrameView` is host-side. **Never expose device memory as a host-accessible
`std::span`.** The renderer’s zero-copy CUDA–OpenGL path (claim C3) must survive
P3 unchanged.

---

## Day 4 — architecture gate (no implementation code before this passes)

Write `docs/cuda-parity-architecture.md` and lock down, each as an explicit
decision with a rationale:

1. The one authoritative simulation facade, and what `LiveSource` calls instead
   of branching on `simulation_ != nullptr`.
2. The backend-independent target/control surface that replaces
   `CommandCenter::tick(Simulation&)`. Name the interface and its methods.
3. The host `FrameView` / device `DeviceSwarmView` boundary, and which consumers
   are allowed which.
4. Target and obstacle upload: who owns the device buffers, when they are
   uploaded, and how obstacle generation changes are detected without
   re-uploading every tick.
5. Controller formula equivalence: term by term, CPU expression → CUDA
   expression, including evaluation order where it affects float results.
6. Control cadence equivalence: the CPU path runs control at `control_dt_ =
   0.02` with 5 × 0.004 s physics substeps (`src/sim/simulation.cpp`,
   `src/render/live/source.cpp:12-13`). State the CUDA cadence and prove it
   matches.
7. Reduced-order physics state transition equivalence (motor lag, quadratic
   drag, thrust-tilt approximation — roadmap rule 4 forbids calling it 6-DoF).
8. Crash, obstacle, formation, mission and command semantics on the device,
   including the cascade-masking rule above.
9. **The parity field list and its explicit numeric tolerances**, with a
   justification for each tolerance. At minimum: position RMS, per-component
   velocity, `armed`, `crashed`, mission completion, and the telemetry fields
   surfaced to the GCS. Discrete fields (`armed`, `crashed`, completion) must
   match exactly — no tolerance.

Do not begin implementation until this document exists and its tolerance table
is committed. Tolerances chosen *after* seeing the results are not evidence.

---

## Day 4–5 — implementation order

Follow this order. Each step lands with its own tests, and the suite stays green
between steps.

1. Common target and control facade (backend-independent).
2. Equivalent controller formulas and cadence.
3. Equivalent physics state transition.
4. Target and obstacle device upload.
5. Crash detection and crashed-state propagation on device.
6. `CommandCenter` / GCS adapter on the new facade.
7. Asynchronous operational readback, with the render path still zero-copy.
8. Acceptance progression: N=25 → 100 → 2,000 → 10,000.

---

## Acceptance gate

- **Existing CPU golden-trace tolerances do not change.** `tests/test_golden_trace.cpp`
  and `tests/test_phase3_trajectory.cpp` must pass with their current gates
  (claim C1: position RMS ≤ 0.05 m plus exact discrete `armed`/`crashed`).
  If a CPU-side refactor perturbs them, the refactor is wrong.
- **Seed-42 spawn layout is preserved.** P2 depends on it
  (`tests/test_seeded_initialization.cpp`, claim C2). Verify, do not assume.
- Compare CPU and CUDA under **identical initialization, obstacles, targets and
  command sequences** — the same seed, the same scenario, the same command
  script.
- Record measured values against the pre-committed tolerances for position RMS,
  crash state, mission completion and telemetry fields, in both the tests and
  the evidence file.
- **Do not require full host-state readback to populate the CUDA `FrameView`.**
  A parity implementation that stalls the frame on a device-to-host copy defeats
  claim C3.
- Re-run the allocation probes (`tests/test_step_allocations.cpp`, claim C9).
  Hot paths stay allocation-free.
- State-changing GCS commands are enabled for 10,000 CUDA agents **only after**
  this gate passes.

### Test matrices

```bash
cmake --build --preset dev
ctest --preset dev --output-on-failure
```

```bash
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

Baselines to beat, from `docs/evidence/p1-measurement-integrity.md`: `dev`
173/173, `windows-cuda` 178/178. Any new test count must be additive.

---

## Day 5 — GO/NO-GO, recorded either way

Write `docs/evidence/p3-cuda-parity.md` containing:

- The hardware/toolchain manifest (reuse the table in
  `docs/evidence/p0-baseline.md`; state it explicitly if anything differs).
- Exact command lines, commit hash, and raw artifact paths for every number.
- The pre-committed tolerance table, then the measured values beside it.
- Results at each N in the progression, including any N that failed.
- The GO/NO-GO decision, with the reasoning.

Then update `docs/paper-claims.md`:

- **GO:** move C5 from `P3-gated` to `Available`, cite this evidence file, and
  state the allowed manuscript wording.
- **NO-GO:** move C5 to `Unavailable`, and record the required Methods /
  Limitations split (CPU closed-loop and CUDA kinematic-scale as two separate
  experiments).

Do not leave C5 at `P3-gated` at the end of P3.

---

## Non-negotiable rules

These come from the roadmap’s “Locked accuracy rules”. They are not open to
re-litigation inside this task.

1. **The renderer is complete.** R0–R11 are frozen. Touch renderer code only if
   a defect actually invalidates a publication measurement, and say so in the
   evidence file.
2. Never write “bit-exact simulation”. The simulation is *numerically verified
   against a pinned Python reference using explicit component and trajectory
   tolerances*. Byte-for-byte NumPy PCG64 applies **only** to benchmark workload
   initialization.
3. No 10,000-agent closed-loop CUDA/GCS claim until this gate passes.
4. The physics model is *a reduced-order translational model with motor lag,
   quadratic drag, and a thrust-tilt approximation*. Not 6-DoF, not
   high-fidelity.
5. Never report unmodelled `yaw`, `health`, sensor or communication values as
   measurements (claims C13, C14). They stay marked unavailable.
6. Every quantitative claim is traceable to a raw CSV, an exact command line, a
   commit, and a hardware manifest.
7. **Report failures faithfully.** If parity fails at N=2,000, the answer is
   NO-GO with evidence — not a loosened tolerance.

---

## Working agreement

- **Start by re-running the Day-3 gate**, per the roadmap’s daily execution
  rule:
  ```bash
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p2_acceptance.ps1 -Preset windows-msvc -OutputRoot docs/evidence/p2-sample
  ```
  If it is red, fix it before starting P3.
- Work test-first. A parity claim without a test that would fail on divergence
  is not a parity claim.
- Never `stash`, `reset`, `revert`, or discard user work. Never `push`, tag, or
  create a release. Commit on a `p3-cuda-parity` branch.
- Do not add unapproved `.py` files under `scripts/` — the retirement gate
  (`tests/check_retirement.cmake`) checks that directory. Tooling belongs in
  `paper/tools/`.
- Raw artifacts are immutable. Aggregation writes new files.
- Ask before: changing any existing tolerance, changing the seed-42 layout,
  touching renderer code, or modifying `docs/superpowers/plans/*` (user-owned).

---

## Definition of done

- [ ] `docs/cuda-parity-architecture.md` exists, with the tolerance table
      committed *before* implementation.
- [ ] `dev` and `windows-cuda` matrices pass, with new parity tests added.
- [ ] Golden-trace and seeded-initialization tests unchanged and green.
- [ ] Allocation probes green; renderer zero-copy path intact.
- [ ] Parity measured and recorded at N=25, 100, 2,000, 10,000.
- [ ] `docs/evidence/p3-cuda-parity.md` written, with the GO/NO-GO decision.
- [ ] `docs/paper-claims.md` C5 resolved to `Available` or `Unavailable`.
- [ ] Working tree contains only intentional P3 changes; no tag created.
