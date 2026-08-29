# MDPI Drones 2026 — Seven-Day Paper Roadmap

> This document defines the seven-day execution sequence. Renderer phases
> R0–R11 are complete and the renderer will not be redesigned during this
> sprint. Existing R0–R11 acceptance evidence will be reused as publication
> evidence, with only the measurements required for the paper rerun.

**Goal:** By the end of Day 7, produce (1) a 150–300-word English abstract ready
for submission to Drones 2026, (2) a complete systems/infrastructure manuscript
draft for MDPI *Drones*, (3) raw data and figures supporting every quantitative
claim in the manuscript, and (4) a publishable code/data release candidate.

**Primary paper direction:** A large-scale UAV multi-agent simulation
infrastructure combining native C++20 CPU/CUDA execution paths, CUDA–OpenGL
zero-copy visualization, an operational GCS and telemetry layer, and
reproducible acceptance evidence.

**Schedule:** Seven calendar days. Work proceeds through three parallel tracks:

- **Code track:** measurement integrity → experiment infrastructure → CUDA
  feature parity → ablation.
- **Data track:** existing R0–R11 evidence inventory → new experiments →
  statistics → figures.
- **Publication track:** literature → methods/architecture → results →
  conference abstract → full draft.

---

## Locked accuracy rules

1. **The renderer is complete.** Do not add art, shader, or UI features. Modify
   R11 code only if a defect invalidates a publication measurement.
2. **The complete simulation is not bit-exact against the golden traces.** The
   correct statement is: “numerically verified against a pinned Python
   reference using explicit component and trajectory tolerances.” The
   byte-for-byte NumPy PCG64 claim applies only to benchmark workload
   initialization.
3. Do not claim **10,000-agent closed-loop CUDA/GCS control** until the CPU and
   CUDA paths execute the same model. That claim becomes available only if the
   Day 5 CUDA-parity gate passes.
4. Do not call the physics model a high-fidelity 6-DoF quadrotor model. The
   correct description is: “a reduced-order translational model with motor lag,
   quadratic drag, and a thrust-tilt approximation.”
5. APF ablations are not separate ORCA/CBF baselines and do not demonstrate a
   multi-algorithm controller platform.
6. Do not report unmodelled yaw, health, sensor, or communication values as real
   measurements. Mark them unavailable or state them as explicit limitations.
7. Every quantitative manuscript claim must be traceable to a raw CSV, exact
   command line, commit, and hardware manifest.

---

## Seven-day schedule

| Day | Code track | Data track | Publication track | End-of-day gate |
|---|---|---|---|---|
| **1** | P0 publication hygiene, README/CFF accuracy, collision and sensor debt | Inventory R0–R11 evidence | Contribution statement, title, manuscript outline, literature start | Clean test baseline + claims ledger |
| **2** | Two-level benchmark, RTF, CPU-only benchmark, statistics | Audit benchmark/R3/R7/R10/R11 CSVs | Methods: current architecture and verification terminology | P1 measurement acceptance |
| **3** | Headless metrics export, `--seed`, `--sim-duration`, batch runner | Sample seed×N×scenario run | Related Work + Experimental Setup draft | P2 end-to-end sample data |
| **4** | CUDA parity: common controller/physics/target/obstacle/crash/command surface | Small-N CPU↔CUDA parity sweep | Architecture and Limitations draft | N=25/100 parity gate |
| **5** | Finish CUDA parity, runtime APF ablations | N=2,000/10,000 stress, parity, and allocation tests | Conference abstract v1 + Results table shells | Go/no-go for the 10k/GCS claim |
| **6** | Fix only blockers found by experiments | Full experiment campaign, aggregation, figures | Results/Discussion/Conclusion | Figure and table freeze |
| **7** | Release verification, candidate release commit | Raw-data manifest, reproduction smoke test | Final conference abstract + complete manuscript draft | Publication release candidate |

### Daily execution rule

- Begin each day by rerunning the previous day's acceptance gate.
- If a gate is red, do not start the next feature. Fix it during the same day.
- Do not postpone manuscript writing until Day 7. From Day 1 onward, connect
  every result directly to its intended table or figure.
- Run the complete renderer acceptance matrix on Days 1 and 7. During other
  days, run renderer tests relevant to the dependency being changed.

---

## P0 — Publication accuracy and clean baseline (Day 1)

**Detailed plan:**
`docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md`

### Scope

- Confirm licensing and copyright ownership, then add `LICENSE`.
- Remove false “bit-exact simulation” and unified CPU/CUDA claims from the
  README and CFF metadata.
- Inventory asset provenance and exclude unknown assets from publication figures.
- Document `collision_radius=0.3 m` as a legacy crash trigger. Treat `0.654 m`
  only as a conservative geometry-derived contact threshold.
- Remove dead sensor configuration fields and assignments from active C++ code
  without changing historical golden-fixture metadata.
- Correct the README architecture diagram so it shows the two current execution paths.
- State yaw and health availability limitations in the README and UI text.

### Exit criteria

- Developer and Windows CUDA test matrices pass.
- R11 acceptance evidence remains valid.
- `LICENSE`, draft `CITATION.cff`, `docs/asset-licenses.md`,
  `docs/collision-model.md`, and `docs/paper-claims.md` exist.
- Do **not** create the release tag yet. Tag only after the evidence and
  manuscript commit are frozen on Day 7.

---

## P1 — Measurement integrity (Day 2)

### Design

Do not use one benchmark to conflate two different workloads:

1. **Backend microbenchmark:** Measures the CPU and CUDA `ISwarmBackend`
   implementations running the same simplified backend workload. Name the
   workload and cadence explicitly; do not present it as `Simulation::step()`.
2. **End-to-end simulation benchmark:** Measures the real application path. On
   CPU it runs `Simulation::step()`. On CUDA it uses the semantically equivalent
   unified path after P3. Until P3 is complete, report the CUDA cell as
   `not_available`.

### Tasks

- Guard CUDA headers and code with `DRONE_HAS_CUDA`; make the CPU benchmark
  available in a CPU-only build.
- Add `--mode backend|end-to-end`, `--drones`, `--samples`, `--repeats`,
  `--seed`, and `--csv` options.
- For every independent repeat, report mean, median, p95, p99, standard
  deviation, sample count, and RTF.
- Keep sequential samples within one process distinct from independent
  process-level repeats in the CSV schema.
- Write hardware, OS, compiler, build type, CUDA/driver, and commit metadata to
  a sidecar manifest.
- Update `gpu_crossover_n` only from semantically equivalent end-to-end CPU/CUDA
  measurements. Otherwise remove the automatic crossover claim from the README.
- Separate a CUDA **compile-only** CI job from a CUDA **runtime** acceptance job
  on real GPU hardware. Installing a toolkit on a hosted runner is not a GPU test.

### Exit criteria

- The CPU backend benchmark runs on a CPU-only machine.
- Backend and end-to-end results use distinct `mode` values.
- A test verifies RTF as `simulated_seconds / wall_seconds`.
- An evidence note explains why old and new benchmark numbers are not directly comparable.

---

## P2 — Experiment infrastructure (Day 3)

**Status:** Complete (2026-08-26). The acceptance record is
`docs/evidence/p2-experiment-infrastructure.md`; retained sample evidence is in
`docs/evidence/p2-sample/`.

P2 now produces deterministic, exact-simulated-time CPU experiments while
preserving the seed-42 NumPy-PCG64 layout. `MetricsRecorder` writes `p2-v1`
through a bounded background writer, `p2-metadata-v1` records run provenance,
and the isolated PowerShell matrix runner plus the non-mutating Python
aggregator retain raw artifacts and produce confidence intervals. The accepted
six-cell CPU smoke recorded 41 rows per 10-second run, exact final times, and
zero drops. P3 remains a separate, evidence-gated parity requirement.

### Tasks

- Add `--seed` and wall-clock-independent `--sim-duration` options to `drone-sim`.
- Connect `OperationsMonitor` to the headless execution path.
- Let `MetricsRecorder` consume not only `TelemetrySnapshot`, but also
  `SwarmState`, mission start/target metadata, and command/scenario lifecycle
  data when required.
- Export simulation time, active/total count, center/radius, speed, minimum
  separation, formation error, crash count, conservative contact count, path
  length, completion status/time, and deadlock state.
- Do not perform file I/O on the control tick. Use a preallocated bounded queue
  and background writer, verified by an allocation probe.
- Add `scripts/run_experiments.ps1` for the
  seed×N×scenario×backend×controller matrix.
- Do not add an unapproved `.py` file under `scripts/`; the retirement gate
  checks that directory. Put aggregation/figure tools under `paper/tools/`, or
  deliberately update the allowed-file test with justification.

### Exit criteria

- Identical `--seed` and configuration produce identical raw results.
- `--sim-duration 10` stops at exactly ten simulated seconds.
- One command completes a 3-seed × 2-N × 1-scenario smoke matrix.
- Every run has a configuration, commit, and hardware manifest.

---

## P3 — CPU/CUDA feature parity (Days 4–5)

### Day 4 architecture gate

Before editing code, write `docs/cuda-parity-architecture.md` and lock down:

- One authoritative simulation facade.
- A backend-independent target/control surface for `CommandCenter`, replacing
  its direct dependence on `Simulation&`.
- The distinction between host `FrameView` and device `DeviceSwarmView`.
- Never represent device memory as host-accessible `std::span`.
- Target/obstacle upload ownership and frequency.
- Equivalent controller formulas and control cadence on CPU and CUDA.
- Equivalent reduced-order physics state transitions on CPU and CUDA.
- Crash, obstacle, formation, mission, and command semantics.
- Parity fields and explicit tolerances.

### Implementation order

1. Common target and control facade.
2. Equivalent controller formulas and cadence.
3. Equivalent physics state transition.
4. Target and obstacle device upload.
5. Crash detection and crashed-state propagation.
6. CommandCenter/GCS adapter.
7. Asynchronous operational readback while the render path remains zero-copy.
8. Acceptance progression: N=25 → 100 → 2,000 → 10,000.

### Acceptance gate

- Existing CPU golden-trace tolerances do not change.
- Compare CPU and CUDA with identical initialization, targets, obstacles, and
  command sequences.
- Record tolerances for position RMS, crash state, mission completion, and
  telemetry fields in both tests and evidence.
- Do not require full host-state readback to populate CUDA `FrameView`.
- Enable state-changing GCS commands for 10,000 CUDA agents only after this gate passes.

### Day 5 go/no-go

- **GO:** If parity passes, the manuscript may claim a “GPU-accelerated
  closed-loop platform.”
- **NO-GO:** If parity does not pass, describe CPU closed-loop execution and the
  CUDA kinematic/renderer-scale path as separate experiments. State the split
  explicitly in Methods and Limitations.

---

## P4 — APF ablation and experiment campaign (Days 5–6)

### APF ablations

- `apf-full`
- `apf-no-tangent`
- `apf-no-lookahead`
- `apf-no-closing-rate`
- `apf-naive`

These are ablations of one APF family, not separate baseline algorithms.

### Minimum paper matrix

- N ∈ {100, 500, 1,000, 2,000, 5,000, 10,000}.
- Run the grid at every N; run all-pairs only up to the largest practical N.
- At least ten independent repeats; use 30 seeds for stochastic mission outcomes.
- Define measurable success criteria for at least two existing primary
  scenarios and one density/stress scenario.
- Run the full matrix on the primary machine and a crossover subset on any
  additional accessible GPU.
- Evaluate zero-copy vs host readback/CPU packing, telemetry on vs off, grid vs
  all-pairs, APF ablations, and quality presets.

### Optional; must not delay the core matrix

- NVML energy measurement.
- A third GPU.
- 25k/50k agents.
- A float3/float4 code variant.
- Four new application scenarios.

### Exit criteria

- Never modify raw data; cleaning and aggregation produce separate files.
- Every table and figure lists its source CSV files.
- Report statistical methods and failed/timed-out runs.
- If results use one primary machine, state hardware generalizability as a limitation.

---

## P5 — Publication package and writing (Days 1–7, final on Day 7)

### Manuscript structure

1. Introduction and Contributions.
2. Related Work.
3. Architecture and Implementation.
4. Verification and Experimental Methodology.
5. Results.
6. Discussion.
7. Limitations and Threats to Validity.
8. Conclusions.

### Required publication outputs

- A 150–300-word conference abstract.
- A complete English manuscript draft.
- Vector architecture and data-flow figure.
- Scalability, RTF, ablation, zero-copy, and telemetry figures.
- `LICENSE`, `CITATION.cff`, and asset-license inventory.
- Draft Data Availability Statement.
- `docs/reproduce.md` and a data manifest.
- Code/data release candidate.

### Literature

Do not use a citation quota. Cover the seminal methods and current direct
comparators completely. Start the literature review on Day 1 and update it daily.

### Release

- Create a tag only after full Day 7 verification.
- Recommended tag: `paper-v1.0.0`.
- The Zenodo deposit must reference the same commit and experiment-data manifest.
- If no DOI exists yet, do not leave a fake or placeholder DOI in the CFF.

---

## Final Day 7 acceptance checklist

- [ ] Developer test matrix passes.
- [ ] Windows CUDA test matrix passes.
- [ ] Relevant R11 acceptance passes again; renderer results are unchanged.
- [ ] CPU-only benchmark runs.
- [ ] End-to-end benchmark and RTF results exist.
- [ ] Batch runner reproduces an identical seed.
- [ ] CUDA parity GO/NO-GO decision is recorded with evidence.
- [ ] One command generates all figures from raw CSVs.
- [ ] Every manuscript number appears in the evidence manifest.
- [ ] Conference abstract is 150–300 words and matches completed results.
- [ ] Methods, Results, Discussion, and Limitations are complete in the manuscript draft.
- [ ] Licensing, copyright, and asset details are confirmed by the user.
- [ ] The working tree contains only intentional release changes.
- [ ] The release commit is verified before creating the tag.

## Next step

Execute Day 1/P0. Detailed P1–P5 task plans may be prepared in parallel on Day
1, but no detailed plan may weaken the accuracy rules in this roadmap.
