# Prompt — P4: APF ablation and experiment campaign (Days 5–6)

> Paste this whole file as the opening message of a fresh session.
> Companion to `docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`
> (§ P4). That roadmap wins any conflict with this prompt.

---

## Where the project stands

Branch `p3-cuda-parity`, clean tree, no git tags. P0–P3 are complete.

| Phase | State | Record |
|---|---|---|
| P0 publication hygiene | done | `docs/evidence/p0-publication-hygiene.md` |
| P1 measurement integrity | done | `docs/evidence/p1-measurement-integrity.md` |
| P2 experiment infrastructure | done | `docs/evidence/p2-experiment-infrastructure.md` |
| P3 CPU/CUDA parity | **GO** | `docs/evidence/p3-cuda-parity.md` |
| **P4 ablation + campaign** | **this task** | to be written |
| P5 manuscript | partial | — |

**Read before writing any code:** the P4 section of the roadmap,
`docs/paper-claims.md` (especially C11, C15, C16, C17), and
`docs/evidence/p3-cuda-parity.md`.

### What P3 changed that P4 depends on

- `Simulation` is the one authoritative facade for both backends and implements
  `ISwarmControl`. CPU and CUDA run the same model, the same 0.020 s control
  tick, and the same five 0.004 s physics substeps.
- Headless `drone-sim` runs the full model on either backend;
  `tick_seconds_for` is 0.020 s for both. Scripted scenarios work on
  `--backend gpu`.
- Parity is measured and passing at N = 25, 100, 2,000 and 10,000. **A CUDA
  campaign run is now a legitimate measurement of the same model the CPU
  runs** — that was not true before P3.

Do not re-litigate P3. If a P4 measurement contradicts it, stop and report
rather than adjusting either.

---

## Mission

Produce the manuscript's Results data: a scalability and ablation campaign with
real statistics, from immutable raw CSVs, with every number traceable to a
command line, a commit, and a hardware manifest.

P4 is where the paper's Section 5 comes from. Its output is data and its
integrity, not features.

---

## What already exists — do not rebuild it

P2 built the experiment plumbing. Use it.

- `drone-sim` already accepts `--seed`, `--sim-duration`, `--metrics`,
  `--metadata`, `--metrics-period`, `--scenario`, `--backend`, `--all-pairs`,
  `--drones`, `--no-websocket` (`src/app/options.cpp`).
- `MetricsRecorder` writes schema `p2-v1` through a bounded background writer
  with an allocation probe proving the control tick stays allocation-free.
- `scripts/run_experiments.ps1` runs a seed × N × scenario × backend matrix
  with per-run manifests.
- `paper/tools/aggregate_metrics.py` validates and aggregates without mutating
  raw input, producing means, sample standard deviations and 95% confidence
  intervals.
- P3 adds a second, stricter pattern worth copying:
  `scripts/p3_acceptance.ps1` refuses to overwrite raw evidence, pins source
  hashes, and stages expensive cells behind `-MaximumN`.

Extend these. Do not write a parallel runner or a second aggregator.

---

## The gap, already located

### 1. There is no controller axis anywhere

`src/app/options.cpp` has no `--controller` option and
`scripts/run_experiments.ps1` has no controller dimension. Both need one.

### 2. The ablation knobs already exist as configuration

This is the good news — the ablations are configuration variants, not new
controller code. In `src/core/config.hpp`:

| Ablation | Change from default |
|---|---|
| `apf-full` | none (baseline) |
| `apf-no-tangent` | `obstacle_tangent_gain = 0` (default 8.0) |
| `apf-no-lookahead` | `obstacle_lookahead_time = 0` (default 0.4) |
| `apf-no-closing-rate` | `drone_approach_boost = 0` and `obstacle_approach_boost = 0` (defaults 1.5, 3.5) |
| `apf-naive` | all of the above at once |

`src/sim/controller.cpp` already branches on `obstacle_lookahead_time > 0`, so
verify each knob actually disables its term rather than assuming it does —
write a test per ablation that proves the term is inert.

**The CUDA controller must honour the same configuration.** P3's parity gates
run with defaults; an ablation that silently applies on CPU only would make
every CUDA ablation cell wrong. Add a parity check for at least one non-default
ablation before running the campaign.

### 3. Scenarios have no success criteria

`demo`, `patrol`, `survey`, `orbit`, `showcase`, `arrow_dance` are
demonstration sequences. The roadmap requires measurable success criteria for
at least two primary scenarios and one density/stress scenario. Define them
explicitly — completion time, coverage, separation violations, deadlock — and
put the definition in the evidence record, not only in code.

---

## The matrix

From the roadmap. Treat as the minimum, not the target.

- N ∈ {100, 500, 1,000, 2,000, 5,000, 10,000}.
- Uniform grid at every N; all-pairs only up to the largest practical N.
- **≥10 independent repeats**; **30 seeds** where the mission outcome is
  stochastic.
- Axes to evaluate: APF ablations, grid vs all-pairs, zero-copy vs host
  readback/CPU packing, telemetry on vs off, quality presets.
- Full matrix on the primary machine; a crossover subset on any other
  accessible GPU.

**Budget the campaign before running it.** Compute the expected wall time per
cell from the P1 aggregates and the P3 measured costs, write the estimate down,
and stage the expensive cells behind an explicit flag as
`scripts/p3_acceptance.ps1` does. A campaign that has to be abandoned halfway
produces no usable statistics.

Optional and explicitly **not** allowed to delay the core matrix: NVML energy,
a third GPU, 25k/50k agents, a float3/float4 variant, new application
scenarios.

---

## Non-negotiable rules

1. **Ablations are not baselines.** Claim C16 in `docs/paper-claims.md` is
   `Unavailable` and stays that way. These are ablations of one APF controller
   family. Never write, plot, or imply "multi-algorithm platform", and never
   present an ablation as ORCA, CBF, MPC or any other named method.
2. **Raw data is immutable.** Cleaning and aggregation write separate files.
   Never edit, re-run over, or delete a raw CSV that has been recorded.
3. **Every table and figure lists its source CSV files.** A number without a
   path is not evidence.
4. **Report failures.** Failed, timed-out, and skipped runs appear in the
   record with their reason. A campaign that reports only successful cells is a
   biased campaign.
5. **State hardware generalizability as a limitation.** All results come from
   the single machine in `docs/evidence/p0-baseline.md` unless a second GPU is
   genuinely used.
6. **Asset provenance blocks figures.** C17 is `Unavailable`: all nine binary
   assets in `docs/asset-licenses.md` are `REPLACE` or `DO-NOT-USE-IN-PAPER`.
   No figure containing `assets/` content — including every existing
   `docs/evidence/*.png` screenshot — may go into the manuscript. Plots of CSV
   data are unaffected. Do not resolve C17 by assertion; if a figure needs an
   asset, stop and report.
7. **Performance claims belong to P1.** C11 permits only "legacy simplified
   backend dispatch threshold at N=1,250" and forbids describing it as an
   end-to-end crossover. If P4 produces end-to-end CPU/CUDA timing, that is new
   evidence and needs its own methodology statement — it does not retroactively
   validate the old threshold.
8. **Do not add `.py` files under `scripts/`** — the retirement gate
   (`tests/check_retirement.cmake`) checks that directory. Tooling goes in
   `paper/tools/`.
9. Do not tag, push, or create a release. Do not modify
   `docs/superpowers/plans/*` (user-owned). Never stash, reset, revert, or
   discard user work.

---

## Statistical requirements

- Report mean, sample standard deviation, and 95% confidence intervals; state
  the method used to compute them.
- Report the repeat count for every cell.
- Box plots for distributions, not bar charts of means alone.
- Distinguish sequential samples within one process from independent
  process-level repeats, as P1's schema already does.
- Where a metric is only sometimes exact — `minimum_separation` carries an
  exactness flag — aggregate only comparable values and say so.

---

## Working agreement

- Start by re-running the P3 gate to confirm the baseline is still green:
  ```bash
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw
  ```
  It reuses the pinned small cells and must report them green without
  re-measuring. If it is red, fix that before starting P4.
- Work test-first. Every ablation needs a test proving its term is actually
  disabled, and the runner needs a test proving the controller axis reaches the
  binary.
- Commit at the end of every task, with its tests green.
- Baselines to stay above: `dev` 225/225, `windows-cuda` 257/257. New tests are
  additive; existing golden-trace, seed-42, allocation and zero-copy tests must
  not change.
- Ask before: changing any P3 tolerance or gate, changing the seed-42 layout,
  touching renderer code, or reducing the matrix below the roadmap minimum.

---

## Definition of done

- [ ] `--controller` reaches `drone-sim`, with a test per ablation proving the
      term is inert, on **both** backends.
- [ ] At least one non-default ablation passes a CPU/CUDA parity check.
- [ ] `scripts/run_experiments.ps1` carries the controller axis and refuses to
      overwrite raw evidence.
- [ ] Measurable success criteria defined and recorded for two primary
      scenarios and one density/stress scenario.
- [ ] The core matrix has run with ≥10 repeats (30 seeds where stochastic), and
      its wall-time budget was written down before it ran.
- [ ] Aggregation produces separate files from immutable raw data, with
      confidence intervals and repeat counts.
- [ ] Every failed, timed-out or skipped cell appears in the record.
- [ ] An evidence record exists naming every source CSV, the hardware manifest,
      the statistical method, and the limitations (single machine, C16, C17).
- [ ] `dev` and `windows-cuda` matrices pass; no tag created; working tree
      contains only intentional P4 changes.
