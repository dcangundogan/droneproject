# Publication claims ledger

**Status:** Day 1 (P0) · **Baseline commit:** `0ed38a2`

Every quantitative or capability claim that may appear in the MDPI *Drones*
manuscript is registered here with the concrete artefact that supports it. A
claim with no row in this table may not be written. A claim whose status is not
`Available` may not be written in the present tense.

Terminology rule used throughout: **parity is not validation.** Agreement with
the retired Python oracle establishes port correctness, not physical validity.

## Status vocabulary

| Status | Meaning |
|---|---|
| `Available` | Evidence exists in this repository today and is reproducible by a listed command. |
| `P1-gated` / `P3-gated` | The claim becomes writable only if a specific later gate passes. |
| `Unavailable` | No evidence exists. The claim must not appear in the manuscript at all. |

## Primary claims

| ID | Claim | Status | Evidence | Allowed manuscript wording |
|---|---|---|---|---|
| C1 | The native C++ simulation agrees with the pinned Python reference | Available | `tests/test_phase3_trajectory.cpp` (position RMS gate `rms <= 0.05` m plus exact discrete `armed`/`crashed` match); per-scenario RMS recorded in `docs/cpp-port-notes.md` Phase 3 checkpoint: arrow `2.60928e-06` m, helix `4.67505e-06` m, rings `9.76535e-05` m, grid→circle `3.08488e-06` m, default-obstacle waypoint `1.12928e-05` m | "numerically verified against a pinned Python reference using explicit component and trajectory tolerances". **Never** "bit-exact simulation" or "bit-exact golden traces". |
| C2 | Benchmark workload initialization reproduces NumPy PCG64 `default_rng(42)` byte-for-byte | Available | `tests/test_spatial_grid.cpp`, case *"native benchmark workload matches NumPy PCG64 seed 42"* — exact `==` float comparison against nine positions and nine velocities | "byte-for-byte reproduction of the NumPy PCG64 stream **for benchmark workload initialization only**". The byte-for-byte property must always be scoped to workload initialization, never to trajectories. |
| C3 | Live CUDA–OpenGL rendering at 10,000 agents without device-to-host state readback | Available | `docs/cpp-port-notes.md` Phase R3 checkpoint (2026-08-08, MSVC/CUDA Release): 2,100 frames at 2560×1440, VSync off, 300 warm-up frames discarded, final 1,800 measured; CUDA–GL pack CPU p99 `0.342` ms against a `0.500` ms limit, total frame CPU + present p99 `2.397` ms against `16.667` ms, zero dropped frames; a 120-frame Nsight Systems trace reported no device-to-host memcpy | "measured on the hardware listed in the manifest". Scale claim is a **rendering and open-loop kinematic** claim, not a closed-loop control claim — see C5. |
| C4 | Operational telemetry aggregation at 2,000 agents stays inside a 1 ms budget | Available | `docs/evidence/r10-acceptance.md` — ten 600-frame 1600×900 VSync-off trials, best telemetry p99 `0.4243` ms against a 1 ms requirement; `docs/evidence/r11-acceptance.md` — telemetry aggregation CPU p99 `0.5084` ms in the retained R11 High profile `r11-high-cuda-2000.csv`; raw CSVs `docs/evidence/r10-telemetry-cuda-2000.csv` and `docs/evidence/r11-high-cuda-2000.csv` | "inspection and telemetry at 2,000 agents", with the measured p99 and the hardware manifest stated. |
| C5 | Closed-loop CUDA/GCS control of 10,000 agents | Available | `docs/evidence/p3-cuda-parity.md` — CPU/CUDA parity passed every precommitted gate at N = 25, 100, 2,000 and 10,000 with zero discrete mismatches and no threshold-ambiguous checkpoint. Worst measured position divergence anywhere is `4.77e-06` m against a `0.05` m bound; at N=10,000/H=2 s it is `3.82e-06` m against `0.0052` m. Raw: `docs/evidence/p3-raw/n-{25,100,2000,10000}/parity.csv`. | "GPU-accelerated closed-loop platform", stated with the hardware manifest and the tested horizon for each agent count (60 s at N<=100, 10 s at N=2,000, 2 s at N=10,000). Do not generalise beyond those horizons or to other hardware. The pre-large divergence forecast was `not_estimable`, so the large cells were gated only by their own measured bounds — state this in Limitations. |
| C6 | High-fidelity 6-DoF quadrotor flight model | **Unavailable** | None. `src/sim/physics.cpp` drives all four motors with an identical command, has no torque or inertia tensor, and derives roll/pitch from the command vector through a first-order filter. | **Do not use.** The only permitted description is "a reduced-order translational model with motor lag, quadratic drag, and a thrust-tilt approximation". |

## Supporting claims registered on Day 1

| ID | Claim | Status | Evidence | Allowed manuscript wording |
|---|---|---|---|---|
| C7 | R11 renderer acceptance passes and High stays within 15% of the R10 frame-p99 baseline | Available | `docs/evidence/r11-acceptance.md`: High frame p99 `1.0175` ms against an R10 baseline of `0.8966` ms — a 13.48% increase, below the 15% limit of `1.0311` ms; zero dropped frames in `r11-high-cuda-2000.csv` | State the baseline, the limit, and the hardware. Do not present 13.48% as a general renderer cost. |
| C8 | The Low quality preset reproduces the legacy R7 rendering contract exactly | Available | `docs/evidence/r11-acceptance.md`: a deterministic one-frame CUDA/OpenGL capture from `--debug --msaa 2` and from `--debug --quality low` produced the identical SHA-256 digest `21402237594227C5007AD68D157A4A4494AA4812AA9EE67E27DA9C1D9FA202D2` | "byte-for-byte identical rendered frame under a fixed debug capture" — this is a **rendering** determinism claim about one preset, and must never be generalized to the simulation. |
| C9 | Hot paths are allocation-free | Available | `tests/test_step_allocations.cpp` and the allocation-free telemetry refresh case in the `[r10]` set | "verified by an allocation probe test", naming the covered path. |
| C10 | The uniform spatial grid agrees with deterministic all-pairs | Available | `tests/test_spatial_grid.cpp`, case *"CPU spatial grid agrees with all-pairs and preserves discrete state"*; `tests/test_simulation_grid.cpp` | "the production grid search is verified against the all-pairs reference path". Do not present this as a complexity proof — the grid degrades toward all-pairs in dense neighbourhoods, which is unmeasured. |
| C11 | Automatic CPU/GPU backend crossover at N=1,250 | Available only as a legacy dispatch fact; unavailable as an end-to-end crossover claim | `tests/test_backend_selection.cpp` pins the threshold. The source data in `docs/cpp-port-notes.md` Phase 5 came from the historical simplified backend workload, not comparable end-to-end CPU/CUDA simulation. P1 preserves the value and labels its semantics in `src/core/backend.hpp` and the README. | "legacy simplified-backend dispatch threshold at N=1,250" together with the mandatory statement that automatic selection changes execution semantics. **Never** describe it as an end-to-end crossover or parity result. P4 did not change this: Block D's `swarm-benchmark` GPU arm returned `not_available` at every N on CUDA-capable hardware, so P4 produced **no** end-to-end CUDA timing and therefore no crossover of any kind. See `docs/evidence/p4-ablation-campaign.md`. P5 re-measured the GPU arm after repairing the stub that caused Block D's `not_available` rows; **the legacy N=1,250 threshold remains unvalidated by P5's data too.** See the supplementary note directly below this table for what P5 found — that note is evidentiary context, not additional manuscript wording. |
| C12 | Real-time factor at a given agent count | Available per explicitly named P1 benchmark mode | `src/core/benchmark_statistics.cpp`; hand-calculated tests in `tests/test_benchmark_statistics.cpp`; schema `p1-v1` smoke CSVs and manifests listed in `docs/evidence/p1-measurement-integrity.md`. RTF is total simulated seconds divided by total measured wall seconds. | Report only with `mode`, backend, search, N, seed, repeat/sample counts, hardware manifest, and source CSV. Backend-mode and end-to-end RTF are not interchangeable. Smoke results do not establish a broad "real-time up to N agents" boundary. P4 Block D added CPU-only end-to-end RTF at N = 100…10,000 for grid and N = 100…2,000 for all-pairs (`docs/evidence/p4-raw/block-d/benchmark/`). **P5 supersedes that CPU-only figure** with both-backend end-to-end RTF over the same N grids (`docs/evidence/p5-raw/throughput/`, source for `docs/evidence/p5-throughput.md`), measured per design record §6.4 under the same `p1-v1` definitions: `steady_clock`, CUDA samples closed by `cudaDeviceSynchronize` so every figure is wall time, warmups excluded, repeats reconstructing the whole `Simulation`, R-7 percentiles, `n−1` standard deviation. **This does not validate C11's N=1,250 threshold** and is not described as a crossover result for C11's purposes. **Use the steady-state (repeats 2-10) figures in `docs/evidence/p5-throughput.md`, not the raw aggregate, for the RTF-vs-N shape** — four GPU cells (grid N=2,000/10,000; all-pairs N=1,000/2,000) have aggregates that fold in an undiagnosed first-repeat effect that changes the apparent trend; see that record's "Steady-state figures" section. **Exception: for the CPU all-pairs N=1,000 cell, do not use its repeats-2-10 figure unmodified either** — that column still contains a separate, smaller CPU-side anomaly (repeats 1-2 low, repeats 3-10 high); use the repeats-3-10-only figure given in `docs/evidence/p5-throughput.md` for that one cell. Note also that `--seed` does not affect initial conditions in end-to-end mode (`drone::Simulation` always uses its default seed 42; see `docs/evidence/p5-throughput.md`), so repeat spread in either P4 Block D or P5's figures reflects timing noise and `Simulation` reconstruction cost, not sampling variance over trajectories. |
| C13 | Per-drone yaw and health telemetry | **Unavailable** | `yaw` and `health` in `src/core/state.hpp` are never assigned by `src/sim`, `src/cpu`, `src/cuda`, or `src/control`. | Never report as measurements. State as an explicit limitation: heading and health are display placeholders, not modelled quantities. |
| C14 | Sensor noise, estimation, or communication effects | **Unavailable** | No sensor or estimation layer exists. The controller consumes exact state. The four dead sensor configuration fields were removed from active C++ code on Day 1 (P0, Task 4). | State as a limitation: results are optimistic because the controller receives noiseless, delay-free state feedback. |
| C15 | Collision statistics | Available, with a mandatory definition | `src/sim/crash.cpp` triggers on centre-to-centre distance `< collision_radius = 0.3` m. See `docs/collision-model.md`. | Any collision number must name which threshold produced it. P2 exports `legacy_crash_events` and `conservative_contact_events` separately; they are not interchangeable. P3 adds a scale limitation: a trajectory approaching the 0.3 m trigger enters the guard band derived from the position tolerance and its crash state becomes inadmissible, so the parity cells are crash-free and CPU/CUDA crash parity rests on the semantic fixtures in `tests/test_cuda_crash_semantics.cpp`. Collision statistics are not validated at scale; see `docs/evidence/p3-cuda-parity.md`. |
| C16 | APF ablations demonstrate a multi-algorithm control platform | **Unavailable** | The ablations planned for P4 all vary terms inside one APF family. No ORCA, CBF, or MPC baseline exists. | Describe as "ablations of a single APF controller family". Do not describe as separate baseline algorithms or as a multi-algorithm platform. |
| C17 | Asset provenance is cleared for publication figures | **Unavailable** | `docs/asset-licenses.md` — all nine binary assets are `REPLACE` or `DO-NOT-USE-IN-PAPER`. | No figure containing `assets/` content may be published until this is resolved. |

> **Supplementary note on C11 (P5) — evidentiary context, not manuscript
> wording.** Do not lift this paragraph into the manuscript; it exists so a
> reader can see what P5 found without mistaking it for sanctioned phrasing.
>
> Commit `217c7c898cfe9f32840b9822e5c70008f1632419` repaired the stub that
> had caused Block D's `not_available` rows (`measure_end_to_end_repeat` had
> never received the requested `BackendKind`). P5 then re-measured both
> backends end-to-end at N = 100…10,000 (grid) and N = 100…2,000
> (all-pairs); see `docs/evidence/p5-throughput.md`. A crossover is visible
> in that data between N=100 and N=500 on this machine, in both search
> modes. **This crossover is reported only as its own new,
> separately-derived quantity.** It must never be cited as confirming,
> refining, or replacing the N=1,250 legacy dispatch threshold in the C11
> row above — the two come from different workloads (the historical
> simplified-backend microbenchmark vs. the full end-to-end `Simulation`),
> and the P5 crossover was not bisected to an exact N.

## Rules that apply to every row

1. Every quantitative number in the manuscript must be traceable to a raw CSV,
   an exact command line, a commit hash, and a hardware manifest.
2. The ground-effect model in `src/sim/physics.cpp` uses a
   Cheeseman–Bennett-form expression. It must carry a literature citation
   before it appears in Methods.
3. Battery consumption is a constant linear drain and is independent of thrust,
   speed, and mass. No energy, endurance, or range claim may be made from it.
4. Results measured on one machine must state hardware generalizability as a
   limitation.
5. All evidence recorded before the motor-command correction was produced with
   the linear mapping inherited from the Python oracle, which leaves an armed
   vehicle about 3.18 m below its commanded altitude. Contact, path-length,
   completion and CPU/CUDA parity numbers must be re-measured before they are
   claimed for the corrected model. The golden-trace tests (C1) still verify
   the port, with `legacy_linear_motor_command` enabled.

## Change log

- 2026-08-21 (Day 1 / P0): ledger created; C1–C17 registered against the
  `0ed38a2` baseline.
- 2026-08-22 (Day 2 / P1): C11 reclassified as a legacy simplified-backend
  dispatch fact; C12 enabled only for explicitly identified benchmark modes.
- 2026-09-01 (P4): ablation and experiment campaign recorded in
  `docs/evidence/p4-ablation-campaign.md` (2,100 runs, 2026-08-31, no
  failures). **C16 and C17 remain `Unavailable`** — the campaign varies terms
  inside one APF family and adds no baseline algorithm, and no asset provenance
  changed; every P4 figure plots aggregate CSV data only. C12 gains CPU-only
  end-to-end RTF from Block D with its own methodology statement. C11 is
  unchanged and explicitly not validated: Block D produced no end-to-end CUDA
  timing. No new claim was registered, and no claim was promoted.
- 2026-09-01 (P5, Task 2): the stub that produced Block D's `not_available`
  GPU arm was repaired (commit `217c7c898cfe9f32840b9822e5c70008f1632419`);
  the end-to-end throughput sweep was re-run on both backends with identical
  parameters to Block D (`docs/evidence/p5-raw/throughput/`,
  `docs/evidence/p5-throughput.md`). C12 gains both-backend end-to-end RTF,
  superseding the P4 CPU-only figure. C11 gains the note that P5 re-measured
  the GPU arm and that the legacy N=1,250 threshold remains unvalidated by
  it; a crossover visible in the P5 data (between N=100 and N=500 on this
  machine) is recorded only as a new, separately-derived quantity, never as
  a validation of C11. **C16 and C17 remain `Unavailable`** — unchanged by
  this task. No new claim was registered, and no claim was promoted.
