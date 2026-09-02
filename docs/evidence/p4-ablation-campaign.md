# P4 ablation and experiment campaign — evidence record

Status: **complete.** Blocks E, 0, 0b, A, B, C and D have all run. The campaign
is aggregated, and the pre-registered confirmatory family of 36 comparisons has
been evaluated once, over all blocks together, under Holm–Bonferroni.

Design record: `docs/p4-campaign-design.md` (approved 2026-08-30, binding;
amended twice on 2026-08-31). Implementation plan:
`docs/p4-implementation-plan.md`.

All measurements come from the single machine recorded in
`docs/evidence/p0-baseline.md` — AMD Ryzen 7 7840HS, NVIDIA GeForce RTX 4070
Laptop GPU, CUDA toolkit 12.9, driver 616.56, Windows 10.0.26200, built with
the `windows-cuda` Release preset. **Nothing here generalizes to other
hardware**, and that limitation is restated in every section that reports a
time. Per-run hardware is carried in each run's `p2-metadata-v1` sidecar.

## Blocks recorded so far

| Block | Purpose | Cells | Runs | Outcome | Raw |
|---|---|---:|---:|---|---|
| E | Ablation CPU/CUDA parity | 4 | 4 | green | `docs/evidence/p4-raw/block-e/` |
| 0 | Calibration probe, 6.0 m | 12 | 12 | complete; **halt rule fired** | `docs/evidence/p4-raw/block-0/` |
| 0b | Recalibration, 10.8 m | 10 | 10 | complete; **halt rule fired again** | `docs/evidence/p4-raw/block-0b/` |
| A | Scalability, both backends | 10 | 100 | complete, no failures | `docs/evidence/p4-raw/block-a/` |
| B | Ablation, two primary scenarios | 40 | 1 200 | complete, no failures | `docs/evidence/p4-raw/block-b/` |
| C | Density contrast | 20 | 600 | complete, no failures | `docs/evidence/p4-raw/block-c/` |
| D | Throughput and telemetry cost | 20 | 200 | complete, no failures; **GPU benchmark arm unavailable** | `docs/evidence/p4-raw/block-d/` |

Blocks 0 and 0b halted the campaign twice. Both halts, the defects they
exposed, and the checkpoint that closed them are recorded below and were not
edited after the fact. Blocks A–D ran only after the second 2026-08-31
amendment, under the factored matrix that amendment authorised.

Raw CSVs are immutable and are identified by SHA-256 in each block's
`raw-manifest.csv`. Per design record §8.1 the metrics CSVs themselves are not
committed; the index, every `p2-metadata-v1` sidecar, every `stderr.log`, the
raw manifest and the derived aggregates are.

## Block 0 — calibration

Command:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block 0
```

Twelve cells: `apf-full`, `patrol`, dense 6 m spacing, seed 1001,
N ∈ {100, 500, 1000, 2000, 5000, 10000}, both backends, H = 220 s.
All twelve exited 0 and produced a valid CSV and sidecar. No cell failed,
timed out, or was skipped; `excluded-runs.csv` is empty.

Aggregates: `docs/evidence/p4-aggregate/block-0/`.

### Measured wall time against the committed model

The model is design record §9.1, fitted before any measurement to the P1
end-to-end aggregates and the P3 acceptance wall times. The halt rule in §9.4
stops the campaign if any cell exceeds it by more than 1.5×.

| Backend | N | Measured (s) | Modelled (s) | Ratio |
|---|---:|---:|---:|---:|
| cpu | 100 | 3.76 | 7.02 | 0.54 |
| cpu | 500 | 20.41 | 13.26 | **1.54** |
| cpu | 1 000 | 40.77 | 21.06 | **1.94** |
| cpu | 2 000 | 85.06 | 36.65 | **2.32** |
| cpu | 5 000 | 235.57 | 83.43 | **2.82** |
| cpu | 10 000 | 564.93 | 161.39 | **3.50** |
| cuda | 100 | 4.77 | 6.89 | 0.69 |
| cuda | 500 | 5.04 | 7.22 | 0.70 |
| cuda | 1 000 | 5.61 | 7.64 | 0.73 |
| cuda | 2 000 | 7.28 | 8.48 | 0.86 |
| cuda | 5 000 | 24.30 | 10.98 | **2.21** |
| cuda | 10 000 | 62.31 | 15.16 | **4.11** |

Eight of twelve cells exceed the 1.5× limit; the worst is 4.11×. **The halt
rule fires.**

The model was fitted at the shipped automatic formation spacing. The campaign
runs at a pinned 6 m spacing, where every interior drone keeps eight neighbours
inside the APF repulsion radius at every N, so per-tick neighbour work is far
higher than the fit assumed. Design record §9.3 named this as the largest
single risk in the contingency; the probe confirms it. The under-run at small N
on both backends is the fit's deliberate conservatism there.

### Revised projection from measured cost

| Block | Budgeted | Projected | Factor |
|---|---:|---:|---:|
| A — CPU scalability | 0.90 h | 2.64 h | ×2.9 |
| B — ablation, two scenarios | 4.70 h | 9.11 h | ×1.9 |
| C — density contrast | 2.35 h | 4.55 h | ×1.9 |
| D — throughput | 0.35 h | 0.35 h | ×1.0 |
| **Total** | **8.43 h** | **16.65 h** | **×2.0** |
| Total with the ×1.5 contingency | 12.6 h | 24.98 h | ×2.0 |

Block C is projected from the dense measurement and is an upper bound: at the
shipped automatic spacing the swarm is far more dispersed, so its per-tick cost
should be lower.

## Two criteria do not measure what they were intended to measure

The probe was a budget check, but it also produced the first outcome data, and
that data shows two of the three primary outcomes are not fit for purpose. This
is recorded here rather than acted on: design record §4.2 is precommitted and
may not be changed in response to a measurement.

### S1 is satisfied by timeout, not by success

`ScenarioRunner::tick` advances a step when its gate is reached **or** when its
timeout expires (`src/app/scenario.cpp:78`), and the run is marked `completed`
once the last step is consumed either way. In all twelve cells the recorded
`completion_time` is identical to the last digit, `217.74969482421875` s, and
every step lasted exactly its own timeout plus settle and dwell:

| Step | Duration (s) | Timeout + settle + dwell |
|---|---:|---:|
| takeoff | 22.25 | 22.0 |
| grid | 38.00 | 37.5 |
| waypoint ×5 | 31.50 each | 31.5 |

**No step in any cell reached its completion gate.** S1 as written is therefore
satisfied by every run that survives to the horizon, and `completion_time`
carries no information about whether the mission succeeded.

### S4 is triggered by intentional hover

`MetricsRecorder` flags `deadlock` after 5.0 s with mean speed below 0.10 m/s
and centre motion below 0.25 m. A takeoff-and-hold does exactly that. The flag
is raised at **t = 9.5 s, during the takeoff step**, in every cell, before the
mission begins moving. S4 as written cannot distinguish a deadlocked swarm from
a hovering one.

### S2a and S3 fail everywhere, which may be a real finding

| Backend | N | Crashes (S2a) | Terminal formation error (S3) |
|---|---:|---:|---:|
| cpu | 100 | 10 | 4.36 |
| cpu | 1 000 | 65 | 3.42 |
| cpu | 10 000 | 49 | 3.22 |
| cuda | 100 | 9 | 4.09 |
| cuda | 1 000 | 57 | 3.39 |
| cuda | 10 000 | 49 | 3.23 |

S2a requires zero crashes and S3 requires a terminal error at or below 3.0 m;
both fail in every cell. The first crash is at t = 67 s, in the first waypoint
step, with the exact minimum separation falling to 0.42 m — below the 0.654 m
conservative contact threshold. Formation error peaks near 95 m mid-waypoint.

Unlike S1 and S4, this is not obviously a defect in the criterion. At a pinned
6 m spacing the swarm may genuinely be unable to fly this mission, which would
be a legitimate result about the controller at that density. It cannot be
separated from the S1 and S4 problems without a decision on those first.

CPU and CUDA agree closely on all of these, consistent with Block E.

## Block 0b — recalibration after the 2026-08-31 amendment

Ten cells, `apf-full`, `patrol`, **10.8 m** spacing, seed 1001,
N ∈ {100, 500, 1 000, 2 000, 10 000}, both backends, H = 220 s. All ten exited
0; `excluded-runs.csv` is empty. Raw: `docs/evidence/p4-raw/block-0b/`,
aggregates: `docs/evidence/p4-aggregate/block-0b/`.

### The halt rule fires again, harder

| Backend | N | Measured (s) | Modelled (s) | Ratio |
|---|---:|---:|---:|---:|
| cpu | 100 | 3.83 | 7.02 | 0.55 |
| cpu | 500 | 19.40 | 13.26 | 1.46 |
| cpu | 1 000 | 38.18 | 21.06 | **1.81** |
| cpu | 2 000 | 80.12 | 36.65 | **2.19** |
| cpu | 10 000 | 754.58 | 161.39 | **4.68** |
| cuda | 100 | 4.47 | 6.89 | 0.65 |
| cuda | 500 | 4.85 | 7.22 | 0.67 |
| cuda | 1 000 | 5.31 | 7.64 | 0.70 |
| cuda | 2 000 | 7.89 | 8.48 | 0.93 |
| cuda | 10 000 | **284.09** | 15.16 | **18.74** |

The 10 000-agent cells became *more* expensive at the wider spacing, not less:
CUDA went from 62.31 s to 284.09 s and CPU from 564.93 s to 754.58 s. Projected
from measured cost with N = 5 000 already removed and 30 seeds retained, the
core matrix is **41.16 h** against a budgeted 8.43 h — worse than before the
amendment.

### The corrected criteria expose a structural problem

With S1 and S4 corrected, the outcomes are honest, and they say the mission is
never accomplished at any agent count or spacing tried:

| Backend | N | S1 | Gates reached | Crashes | S4 | S3 | Separation floor (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| cpu | 100 | 0 | 0/7 | 11 | 1 | 3.97 | 0.341 |
| cpu | 1 000 | 0 | 0/7 | 71 | 1 | 3.46 | 0.312 |
| cpu | 10 000 | 0 | 0/7 | 50 | 1 | 3.21 | 0.320 |
| cuda | 100 | 0 | 0/7 | 9 | 1 | 4.33 | 0.374 |
| cuda | 1 000 | 0 | 0/7 | 70 | 1 | 3.47 | 0.312 |
| cuda | 10 000 | 0 | 0/7 | 52 | 1 | 3.22 | 0.305 |

**Not one step reached its completion gate in any cell**, at either spacing.
The cause is in the gate itself, not in the controller or the density:
`completion_reached` (`src/control/completion_gate.cpp`) is all-or-nothing — it
returns false the moment *any* live, armed drone is outside tolerance. The
`patrol` waypoint gate demands every drone within 3 m of its slot and 1.5 m in
altitude. A swarm under active APF repulsion holds neighbours apart by up to
the 6 m avoidance radius, so with 100 or more agents at least one drone is
always outside tolerance, and the gate cannot close.

That gate was written for the N = 25 demonstration scenarios. It is not a
swarm-scale mission-success criterion, and S1 as amended is therefore
unreachable by construction rather than by any property this campaign varies.
S4 follows it: the deadlock detector now correctly requires the gate to be
unsatisfied, and the gate is never satisfied.

The consequence for the campaign is that S1 and S4 would be constant across
every cell, so the ablation contrast on two of the three primary outcomes would
have no variance to test. S2a, S2b, S3, S5 and S6 do vary and do discriminate.

Separation floors of 0.305–0.374 m sit just above the 0.3 m crash trigger at
every N, and crash counts are similar at both spacings, so the wider spacing
did not relieve the congestion either.

## Why the GPU appeared to scale badly: an O(N^3) formation assignment

The CUDA backend is not slower than the CPU one. At the 10.8 m spacing it is
2.7x faster at N = 10 000 (284.09 s against 754.58 s) and 10.2x faster at
N = 2 000. The 18.74 figure in the table above is the ratio to the *model*, not
to the CPU.

What is real is that the cost is superlinear in simulated time rather than in
agent count. Diagnostic runs at N = 10 000 on CUDA, seed 1001, `patrol`, 10.8 m
(scratch measurements, not campaign evidence):

| Horizon | Telemetry off | Telemetry on |
|---|---:|---:|
| 20 s | 1.49 s | 2.31 s |
| 60 s | **265.91 s** | 267.81 s |
| 120 s | 272.89 s | 296.85 s |

The whole cost appears between t = 20 s and t = 60 s and then stops growing,
and telemetry is almost irrelevant to it. That window is exactly the grid
formation step, which runs from 22.25 s to 60.25 s.

The cause is `Simulation::install_transition`
(`src/sim/transitions.cpp:27`). Every `set_formation` builds a dense N x N
cost matrix and solves a globally optimal one-to-one assignment with the
Hungarian algorithm. That is O(N^3) in time and O(N^2) in memory, on the host,
single-threaded, and identical for both backends:

| N | Cost matrix | Assignment work |
|---:|---:|---:|
| 2 000 | 16 MB | 8.0e9 |
| 10 000 | 400 MB | 1.0e12 |

There is no large-N guard. A single formation step at N = 10 000 therefore
costs about four minutes and 400 MB regardless of backend, which is why the
fast backend looks disproportionately bad: its own per-tick work is small, so a
fixed host-side cost dominates it.

Consequences that matter to the campaign:

- **No wall time from a scenario containing a formation step measures the
  simulation's per-tick cost.** Blocks 0 and 0b both contain one, so their
  measured times are dominated by a single assignment and are not a sound basis
  for a cost model. The `swarm-benchmark` instrument used by Block D is
  unaffected, because it calls `takeoff` only and never forms.
- The 6.0 m to 10.8 m cost increase at N = 10 000 is a change in the number of
  augmenting iterations the assignment needs from a different starting
  geometry, not a change in neighbour density.
- This is a genuine defect for large-N use, independent of P4.

## Calibration checkpoint: closed, campaign cleared to run

Taken under the second 2026-08-31 amendment (A5–A8).

**Primary outcomes.** S1 and S4 are constant by construction and are demoted to
secondary diagnostics, reported with intervals and no significance claim. The
confirmatory family's primaries become S5 mean path length, S2b conservative
contacts and S6 separation floor — the three continuous outcomes measured to
vary, and the ones that express what the ablated terms are for. The family
stays at 4 × 3 × 3 = 36 comparisons under Holm–Bonferroni. No threshold was
invented; a fractional S1 was rejected because any percentage would have been
chosen after seeing that 100% fails.

**Budget.** Measurement showed N = 10 000 is 93% of the GPU cost and that the
cost is the O(N^3) assignment, not the controller. The axes are factored rather
than thinned, so 30 seeds, all five ablations and the 10 000-agent cell are all
retained:

| Block | Axes | Projected |
|---|---|---:|
| A — scalability | `apf-full`, all N incl. 10 000, both backends, 10 seeds | 3.34 h |
| B — ablation | 5 controllers, N ≤ 2 000, 2 scenarios, 30 seeds | 1.88 h |
| C — density | 5 controllers, N ≤ 2 000, 30 seeds | 0.94 h |
| D — throughput | telemetry on/off, grid vs all-pairs | 0.35 h |
| **Total** | | **6.51 h** |

Against the 8.43 h budget. The §9.1 per-tick model is replaced by the Block 0b
measured table (A7); because that table is fitted to Block 0b, Block 0b cannot
re-validate it, so the checkpoint is closed on the projection fitting the
budget, and the remaining guards for Blocks A–D are the per-run timeout and the
block-level cost check.

**Not fixed, by decision.** The O(N^3) assignment is recorded as a defect and
left in place: fixing it would change formation slot assignment, which the
golden-trace fixtures pin. Under the factored matrix it no longer blocks the
campaign. It must appear in Limitations, together with the fact that the
ablation and density blocks stop at N = 2 000 for that reason.

**Status: Blocks A–D are cleared to run.**

## Blocks A–D — the campaign

Blocks A–D ran on 2026-08-31 under the factored matrix authorised by the second
2026-08-31 amendment (A5–A8). **2 100 runs across 90 cells. Every run exited 0.
No run failed, timed out or was skipped**, so `excluded-runs.csv` is empty in
every block and in the combined aggregate.

The block run counts differ from the implementation plan's Step 1–4 headings
(60 / 1 800 / 900 / 320). Those headings predate amendments A3 and A6, which
removed N = 5 000 and stopped the ablation and density blocks at N = 2 000. The
counts recorded here are the counts that were measured.

| Block | Command | Cells | Runs | Seeds |
|---|---|---:|---:|---|
| A | `p4_campaign.ps1 -Preset windows-cuda -Block A -ContinueExpensive` | 10 | 100 | 1001–1010 |
| B | `p4_campaign.ps1 -Preset windows-cuda -Block B -ContinueExpensive` | 40 | 1 200 | 1001–1030 |
| C | `p4_campaign.ps1 -Preset windows-cuda -Block C -ContinueExpensive` | 20 | 600 | 1001–1030 |
| D | `p4_campaign.ps1 -Preset windows-cuda -Block D -ContinueExpensive` | 20 | 200 | 1001–1010 |

Seed 42 appears nowhere in Blocks A–D; it is reserved for the Block E parity
gate. Each block ran at the commit recorded in its own sidecars: Block A at
`c603ead`, Block B at `5835069`, Block C at `3463a28`, Block D at `d526fa8`.

### Source CSVs and their hashes

The design record requires every source CSV to be identified by SHA-256.
Blocks A-D ran 2 100 processes; of those, 2 000 wrote a per-run `metrics.csv`
file, because the 100 telemetry-off runs in Block D write no metrics CSV at
all (its manifest is legitimately empty -- see the telemetry-off note
below). Every metrics.csv file's individual hash, byte count and row count
is in the committed `raw-manifest.csv` of each block, and those manifests
are themselves hashed here. This is the whole chain: the hash below fixes
the manifest, and the manifest fixes every CSV the campaign consumed.

| Manifest | SHA-256 | Bytes | CSVs listed |
|---|---|---:|---:|
| `block-a/raw-manifest.csv` | `F0E1D8BB0462DEAA7AD0CED40303C55E47BE0BF6AC03451611DA176C34892CBB` | 17 511 | 100 |
| `block-b/raw-manifest.csv` | `EEF45CCE43673121144AD4EB009511B6ADE166A3F6AF4120F5872011D9BB9E8F` | 215 671 | 1 200 |
| `block-c/raw-manifest.csv` | `6F43645933712B99A991B3FD1826D40BC37E2A6B656891368D6F63A91AA95F9F` | 107 251 | 600 |
| `block-d/telemetry-on/raw-manifest.csv` | `F76F4D0FA5112F003EE2BDA440BFEE78F63E849D1121E1F8D4C680211D77784E` | 17 111 | 100 |
| `block-d/telemetry-off/raw-manifest.csv` | `E898299E713CC6388D1E811E4191A853D5CEF45DD344430FF16222B9453D7201` | 31 | 0 |

All paths are relative to `docs/evidence/p4-raw/`. The telemetry-off manifest
lists **zero** CSVs, and that is correct rather than a defect: with telemetry
disabled the simulator writes no metrics CSV, so those 100 runs are evidenced
by their sidecars, `stderr.log` files and index rows alone. Every outcome cell
derived from the telemetry-off arm is consequently reported as `unavailable`,
and its S6 cells as `separation_not_assessable`.

The raw metrics CSVs total roughly 490 MB and are deposited with the release,
not committed (design record §8.1). Verifying them needs nothing that is not in
the repository: the manifest carries a SHA-256, byte count and row count per
file, `index.csv` carries every cell and its status, and each run keeps the
exact command line, commit and hardware manifest in its sidecar.

### Derived aggregates

| Path | Contents |
|---|---|
| `docs/evidence/p4-aggregate/block-{a,b,c,d}/` | Per-block `run-outcomes.csv`, `cell-summary.csv`, `contrasts.csv`, `excluded-runs.csv` |
| `docs/evidence/p4-aggregate/campaign/` | The same four files computed over all blocks at once — 2 100 run rows, 90 cells, 480 contrast rows |
| `docs/evidence/p4-aggregate/figures/` | Five figures and `captions.md` |

Each per-block aggregate is reproduced by one invocation of
`paper/tools/p4_statistics.py --index <block index> --output <block aggregate>`;
Block D takes two `--index` arguments because it has a telemetry-on and a
telemetry-off index. Re-running all four regenerates them byte-identically.

The combined aggregate exists so that Holm–Bonferroni is applied **once** over
all 36 confirmatory comparisons rather than once per block:

```bash
python paper/tools/p4_statistics.py \
  --index docs/evidence/p4-raw/block-a/index.csv \
  --index docs/evidence/p4-raw/block-b/index.csv \
  --index docs/evidence/p4-raw/block-c/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-on/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-off/index.csv \
  --output docs/evidence/p4-aggregate/campaign
```

### Statistical method

Two confidence-interval definitions exist in the toolchain and both are named
here, because they are not interchangeable:

- **`group_ci95`** — the normal-approximation half-width retained from P2 for
  schema compatibility. It is emitted by `paper/tools/aggregate_metrics.py` and
  is **not** used for any table in this record.
- **`group_ci95_t`** — the Student-t interval at 95%, with `n−1` degrees of
  freedom and the `n−1` sample standard deviation. **Every interval in every P4
  table and figure is this one**, reported in `cell-summary.csv` as
  `ci95_t_low` / `ci95_t_high`.

Other methods, all in `paper/tools/p4_statistics.py`:

- Binomial outcomes (S1, S4) use **Wilson** intervals; differences in binomial
  outcomes use **Newcombe** intervals, inverted for the Holm p-value.
- Continuous contrasts use **Welch's** unequal-variance t-test with its 95%
  interval, cross-checked against a tie-corrected **Mann–Whitney U**; a
  disagreement between the two is recorded per row in `test_disagreement`.
- The **confirmatory family is exactly 36 comparisons**: 4 ablations × 3
  configurations (`patrol-dense`, `survey-dense`, `patrol-dense-stress`) × 3
  primary outcomes, controlled by **Holm–Bonferroni at α = 0.05**. A family
  member that could not be computed reserves its rank with p = 1 rather than
  shrinking the family. Every other contrast in `contrasts.csv` is labelled
  `exploratory` and carries **no significance claim**.
- Amendment A5 fixed the primary outcomes as **S5 mean path length, S2b
  conservative contacts and S6 separation floor**. S1 and S4 are constant by
  construction and are reported as secondary diagnostics only.
- S6 aggregates only runs whose minimum separation is exact. A cell in which
  fewer than half the samples are exact is reported as
  `separation_not_assessable` rather than given a value.

### Repeats: attempted and included

| Block | Cells | Repeats per cell | Attempted | Included | Skipped |
|---|---:|---:|---:|---:|---:|
| A | 10 | 10 | 100 | 100 | 0 |
| B | 40 | 30 | 1 200 | 1 200 | 0 |
| C | 20 | 30 | 600 | 600 | 0 |
| D | 20 | 10 | 200 | 200 | 0 |
| **Total** | **90** | — | **2 100** | **2 100** | **0** |

Attempted equals included in every cell of every block. The per-cell
`n_attempted` and `n_included` columns of each `cell-summary.csv` carry this
per outcome, and they are equal throughout.

A cell being fully included is not the same as every outcome being computable
in it. Of the 90 cells, 10 report `separation_not_assessable` for S6 and the
telemetry-off cells report `unavailable` for the mission outcomes, for the
reason given above: no telemetry, no metrics CSV, no outcome. Those are
reported as absent, never as zero.

### Failed, timed-out and skipped cells

**There are none.** All 2 100 runs exited 0 with status `success`.
`excluded-runs.csv` is empty in `block-a`, `block-b`, `block-c`, `block-d` and
`campaign`. No cell was ever re-run into an existing path; the runner refuses
that, and the immutability of the raw tree was not tested by any recovery.

One measurement inside Block D **is** unavailable, and it is not a run failure:
see the throughput section.

### Measured wall time against the Task 11 projection

The §9.1 cost model was replaced by the Block 0b measured table under amendment
A7. The projection below is the one the calibration checkpoint closed on, and
these are the ratios that checkpoint's guard is read against. The halt rule
fires at **1.5×**.

| Block | §9.3 budget | Task 11 projection | Measured | Measured ÷ projection |
|---|---:|---:|---:|---:|
| A — scalability | 0.90 h | 3.34 h | 3.42 h | 1.02 |
| B — ablation | 4.70 h | 1.88 h | 2.32 h | 1.23 |
| C — density | 2.35 h | 0.94 h | 1.39 h | 1.48 |
| D — throughput | 0.35 h | 0.35 h | 0.44 h | 1.26 |
| **Total** | **8.43 h** | **6.51 h** | **7.57 h** | **1.16** |

**The halt rule did not fire.** Block C is the closest at 1.48× and stayed
under. The campaign finished at 0.90× the original §9.3 budget, having been
re-projected against a measured table rather than the discarded fitted model.

Wall time is summed from the `wall_seconds` column of the block indexes. It is
end-to-end process time on the one machine named above and is not a
per-tick cost: as the Block 0b analysis established, any scenario containing a
formation step is dominated by a host-side O(N³) assignment.

## Block A — scalability, both backends

`apf-full`, `patrol`, 10.8 m pinned spacing, seeds 1001–1010, N ∈ {100, 500,
1 000, 2 000, 10 000}, CPU and CUDA arms. Means with `group_ci95_t` intervals:

| Backend | N | S5 mean path length (m) | S2b conservative contacts | S6 separation floor (m) |
|---|---:|---|---|---|
| cpu | 100 | 454.787 [448.517, 461.057] | 20.50 [17.69, 23.31] | 0.352 [0.324, 0.380] |
| cpu | 500 | 446.708 [441.483, 451.932] | 147.80 [142.13, 153.47] | 0.314 [0.307, 0.321] |
| cpu | 1 000 | 463.357 [460.300, 466.414] | 212.10 [196.69, 227.51] | 0.308 [0.304, 0.312] |
| cpu | 2 000 | 483.073 [481.847, 484.299] | 189.90 [174.83, 204.97] | 0.306 [0.303, 0.310] |
| cpu | 10 000 | 496.407 [496.043, 496.771] | 205.80 [181.70, 229.90] | 0.307 [0.303, 0.310] |
| cuda | 100 | 451.898 [445.276, 458.520] | 22.20 [19.49, 24.92] | 0.341 [0.318, 0.365] |
| cuda | 500 | 446.578 [441.315, 451.841] | 141.20 [131.07, 151.33] | 0.310 [0.306, 0.313] |
| cuda | 1 000 | 463.812 [460.815, 466.809] | 221.00 [202.29, 239.71] | 0.306 [0.303, 0.309] |
| cuda | 2 000 | 482.972 [481.807, 484.136] | 193.50 [170.10, 216.91] | 0.306 [0.303, 0.310] |
| cuda | 10 000 | 496.188 [495.897, 496.479] | 236.80 [216.90, 256.70] | 0.309 [0.305, 0.313] |

The two backends agree at every N — the CPU and CUDA intervals overlap in every
row of every outcome. That is consistent with the Block E parity gate, and it
is the strongest statement this campaign supports about backend equivalence at
scale: **agreement of outcome distributions, not a proof of numerical
identity.** P3's scale limitation still stands.

The separation floor sits at 0.306–0.352 m across every cell, just above the
0.3 m crash trigger, and falls as N rises. S1 is 0 in **every one of the 80
assessable cells in the campaign**: no run of any block, controller, scenario,
density or backend ever closed the completion gate. That is the constancy
amendment A5 predicted from the gate's structure, now measured across 2 100
runs rather than 22.

## Block B — the confirmatory family

CUDA, 10.8 m dense spacing, seeds 1001–1030, N ∈ {100, 500, 1 000, 2 000},
`patrol` and `survey`. The family of 36 was evaluated once over the combined
aggregate. **15 of 36 comparisons cleared their Holm threshold.**

| Configuration | Ablation | Outcome | Difference vs `apf-full` | 95% Welch CI | p | Holm rank |
|---|---|---|---:|---|---:|---:|
| stress | no-tangent | S2b | +116.2 | [97.8, 134.7] | 3.8e-18 | 1 |
| survey | no-lookahead | S2b | −181.5 | [−220.2, −142.8] | 1.6e-16 | 2 |
| survey | no-lookahead | S5 | +7.41 | [5.50, 9.33] | 6.1e-13 | 3 |
| stress | no-lookahead | S2b | −75.6 | [−90.2, −61.1] | 3.8e-12 | 4 |
| stress | naive | S2b | +62.7 | [45.9, 79.4] | 8.5e-10 | 5 |
| patrol | no-tangent | S2b | +77.4 | [51.2, 103.7] | 2.3e-08 | 6 |
| patrol | no-lookahead | S2b | −50.5 | [−67.9, −33.2] | 3.4e-08 | 7 |
| stress | no-closing-rate | S2b | +58.0 | [38.9, 77.1] | 1.1e-07 | 8 |
| survey | no-tangent | S5 | −5.60 | [−7.95, −3.24] | 5.0e-06 | 9 |
| stress | no-lookahead | S5 | +2.22 | [1.33, 3.11] | 6.1e-06 | 10 |
| stress | no-tangent | S5 | −2.20 | [−3.11, −1.29] | 9.6e-06 | 11 |
| patrol | no-lookahead | S5 | +7.06 | [3.71, 10.40] | 4.6e-05 | 12 |
| survey | naive | S2b | −78.5 | [−121.6, −35.5] | 4.1e-04 | 13 |
| patrol | no-tangent | S5 | −8.12 | [−12.60, −3.64] | 4.4e-04 | 14 |
| patrol | naive | S2b | +39.8 | [17.8, 61.8] | 4.4e-04 | 15 |

The 21 comparisons at ranks 16–36 did not clear their thresholds and are
reported without a significance claim. Full rows, including Mann–Whitney
cross-checks and Newcombe intervals, are in
`docs/evidence/p4-aggregate/campaign/contrasts.csv`.

Three things in that table are worth stating plainly:

- **Every significant result is on S2b or S5. Not one S6 separation-floor
  comparison cleared Holm.** The two nearest, `no-lookahead` on survey
  (p = 0.0028 against a 0.00238 threshold) and on stress (p = 0.0032 against
  0.0025), both missed. The ablations demonstrably change how far the swarm
  flies and how often it comes close, and this campaign does **not** show they
  change the worst-case separation.
- **The ablations do not all degrade the swarm.** `apf-no-lookahead` *reduces*
  conservative contacts in every configuration (−181.5 on survey, −75.6 on
  stress, −50.5 on patrol) while *increasing* path length. Removing lookahead
  makes the swarm fly further and touch less. A term being ablated is not the
  same as the swarm being made worse, and the sign of each difference is
  reported rather than summarized as "degradation".
- Signs differ **between scenarios** for the same ablation: `apf-naive` is
  +39.8 contacts on patrol and −78.5 on survey. Any manuscript sentence about
  an ablation must name the scenario it holds in.

## Block C — the density contrast, and prediction P-3

CUDA, `patrol`, the shipped **automatic** spacing, seeds 1001–1030, N ∈ {100,
500, 1 000, 2 000} — Block B's dense counterpart at the same controllers, N and
seeds.

Prediction **P-3** stated that under sparse spacing all ablation effects would
be indistinguishable from zero at N ≥ 1 000. The N-wise Welch contrasts at
N = 1 000 and N = 2 000 under sparse spacing, marking intervals that exclude
zero with `*`:

| Ablation | S2b at N=1 000 | S2b at N=2 000 | S5 at N=1 000 | S5 at N=2 000 |
|---|---:|---:|---:|---:|
| no-tangent | +101\* | +122\* | −5.17\* | −2.51\* |
| no-lookahead | −79.0\* | −74.1\* | +6.50\* | +2.57\* |
| no-closing-rate | +44.3\* | +54.3\* | −2.52\* | −1.20\* |
| naive | +48.7\* | +54.4\* | −3.47\* | −1.66\* |

**P-3 is falsified.** Every one of these sixteen intervals excludes zero. The
effects under sparse spacing are not merely non-zero, they are close to the
dense values: `no-tangent` on S2b is +101 sparse against +109 dense at
N = 1 000, and +122 against +116 at N = 2 000.

That near-equality is the substantive finding, and it is larger than the
prediction it breaks. The density axis, as configured, **did not decouple the
swarm**. Design record §3 assumed the shipped automatic spacing disperses a
large-N swarm enough to stop APF interaction; at these agent counts and this
obstacle field, the ablation effects are essentially unchanged by it. Any claim
that a result is a property of "dense" swarms specifically is unsupported by
this campaign, and the §10 requirement to name the spacing behind any large-N
claim is now a measured necessity rather than a precaution.

## Block D — throughput and telemetry cost

Two instruments, one block. Neither carries a mission claim.

### End-to-end throughput: CPU only, and why

`swarm-benchmark --mode end-to-end --backend all`, grid and all-pairs sweeps,
200 samples, 20 warmup, 10 repeats, seed 1001. Methodology is design record
§6.4 and the `p1-v1` definitions in `docs/evidence/p1-measurement-integrity.md`
verbatim: `steady_clock`, CUDA samples closed by `cudaDeviceSynchronize` so
every figure is wall time, warmups never included, repeats reconstructing the
whole `Simulation`, R-7 interpolated percentiles, `n−1` standard deviation.

**The GPU arm produced no measurement.** Every `gpu` row in both sweeps is
`status=not_available` with `samples=0` — 5 rows in the grid sweep, 4 in the
all-pairs sweep. This is not missing hardware and not a failed run: the sidecar
for the same invocation records an RTX 4070 Laptop GPU, CUDA 12.9 and the
`windows-cuda` Release preset, and `drone-sim` used the CUDA backend
successfully for 100 GPU runs elsewhere in this same block. `swarm-benchmark`
could not select the GPU where `drone-sim` could. **The cause is not diagnosed
here**, and it is recorded as an open defect rather than explained away.

The consequence binds the next section: **Block D produced no end-to-end CUDA
timing, so it produced no CPU/CUDA comparison and no crossover of any kind.**

CPU end-to-end, mean over 10 repeats per cell:

| N | grid, mean ms/step | grid RTF | all-pairs, mean ms/step | all-pairs RTF |
|---:|---:|---:|---:|---:|
| 100 | 0.133 | 151.4 | 0.039 | 508.7 |
| 500 | 0.739 | 27.1 | 0.559 | 35.8 |
| 1 000 | 1.371 | 14.6 | 2.222 | 9.1 |
| 2 000 | 2.698 | 7.5 | 8.852 | 2.3 |
| 10 000 | 12.150 | 1.65 | — | — |

All-pairs is faster below N ≈ 500 and loses badly above it, as its N² work
would predict; it was not swept at N = 10 000. This is a CPU neighbour-search
result on one machine, nothing more.

**The grid/all-pairs numerical equivalence check specified in design record
§5.3 was not performed.** Every mission run in Blocks A, B and C used
`neighbor_search=grid`; all-pairs appears in this campaign only as a throughput
axis. The claim that grid and all-pairs agree in *outcome* is therefore
untested by P4 and must not be asserted from it.

### Telemetry cost

`--scenario none`, H = 20 s, seeds 1001–1010, mean end-to-end wall seconds:

| Backend | N | Telemetry on | Telemetry off | Overhead |
|---|---:|---:|---:|---:|
| cpu | 100 | 0.801 | 0.346 | +131.8% |
| cpu | 500 | 2.142 | 1.855 | +15.5% |
| cpu | 1 000 | 3.855 | 3.437 | +12.1% |
| cpu | 2 000 | 7.457 | 7.035 | +6.0% |
| cpu | 10 000 | 48.617 | 47.773 | +1.8% |
| gpu | 100 | 3.528 | 3.231 | +9.2% |
| gpu | 500 | 3.833 | 3.014 | +27.2% |
| gpu | 1 000 | 3.916 | 3.157 | +24.1% |
| gpu | 2 000 | 3.832 | 3.414 | +12.2% |
| gpu | 10 000 | 4.293 | 3.158 | +35.9% |

On CPU the telemetry overhead is a roughly fixed cost that becomes negligible
as simulation work grows — the +131.8% at N = 100 is a 0.46 s constant against
a 0.35 s baseline, not a proportional tax. On GPU, where per-tick work stays
almost flat from N = 100 to N = 10 000, that same near-constant cost stays
visible at every N and is largest in relative terms at N = 10 000.

These are process wall times including startup, not per-tick costs, and they
are 10-repeat means without intervals; the telemetry-off arm writes no metrics
CSV, so it has no per-run outcome data to interval at. Treat this table as an
order-of-magnitude statement about telemetry cost, not a measurement of the
telemetry path.

## The pre-registered predictions

Recorded in design record §3.2 before any measurement, so that confirming them
is a result and contradicting them is a finding. All three are reported the way
they fell.

**P-1 — obstacle-term ablations show their largest effect at N = 100 and N = 500
and dilute monotonically with N. Not supported.**

On S2b, the outcome most directly about obstacle interaction, the effect *grows*
with N instead of diluting. Block B, `patrol`, dense, Welch differences against
`apf-full`:

| Ablation | N=100 | N=500 | N=1 000 | N=2 000 |
|---|---:|---:|---:|---:|
| no-tangent | +17.3 | +67.5 | +109 | +116 |
| no-lookahead | −6.2 | −51.9 | −68.4 | −75.6 |
| no-closing-rate | +6.7 | +9.6 | +44.0 | +58.0 |

Every one of those series is monotone in the direction opposite to the
prediction. On S5 the picture is mixed — `no-tangent` is largest at N = 100
(−22.6 m) and smaller thereafter, which is the predicted shape, but it is not
monotone (−22.6, −1.75, −5.95, −2.20). P-1 is not supported on the outcome it
was about, and holds only partially, non-monotonically, on path length.

The mechanism §3.2 proposed for P-1 — that the fraction of agents entering the
obstacle field falls as N rises — may still be true. It cannot be checked: the
`p2-v1` schema carries swarm-wide aggregates only, so a per-agent restricted
analysis is impossible without a schema change P4 did not make.

**P-2 — the inter-drone half of `apf-no-closing-rate` does not dilute with N
under dense spacing. Supported, and then some.**

It does not dilute: on S2b it rises from +6.7 at N = 100 to +58.0 at N = 2 000,
and on S5 it shows no trend toward zero (−3.84, +0.39, −4.18, −1.36). The
prediction was that per-drone neighbour count being held constant would keep the
effect flat; the effect is not flat, it strengthens. P-2's claim is upheld, but
its stated reasoning does not account for the growth, and this is recorded as
supported-in-direction rather than confirmed-in-mechanism.

**P-3 — under sparse spacing all ablation effects are indistinguishable from
zero at N ≥ 1 000. Falsified.**

Sixteen of sixteen intervals at N ≥ 1 000 exclude zero, at magnitudes close to
the dense ones. The Block C section above gives the table and the consequence.

## Figures

Five figures, generated by `paper/tools/p4_figures.py` into
`docs/evidence/p4-aggregate/figures/`, with `captions.md` naming the source CSV
of each. Every figure reads **only** from `docs/evidence/p4-aggregate/`, and no
figure contains rendered-asset content — claim C17 blocks that, and the
generator refuses any source that is not an aggregate CSV.

| Figure | Shows | Sources |
|---|---|---|
| `f1-scalability.png` | Block A outcome curves against N, both backends, `group_ci95_t` bands | `block-a/cell-summary.csv` |
| `f2-ablation-distributions.png` | Per-run box plots by controller, patrol and survey | `block-b/run-outcomes.csv` |
| `f3-density-contrast.png` | Dense against sparse box plots per controller (P-3) | `block-b/run-outcomes.csv`, `block-c/run-outcomes.csv` |
| `f4-confirmatory-forest.png` | All 36 comparisons, Welch differences and intervals, Holm-significant filled | `campaign/contrasts.csv` |
| `f5-dilution-with-n.png` | Ablation effect against N (P-1, P-2) | `block-b/contrasts.csv` |

Distributions are drawn as box plots over the individual runs — quartiles,
median, 1.5 IQR whiskers, outliers plotted. **No figure in this record is a bar
chart of means.**

## Limitations

Design record §10, unabridged, carried into the manuscript:

1. **Single machine.** Everything is from `docs/evidence/p0-baseline.md`. The
   second-GPU crossover subset is **not available** and is stated as such
   unless a second GPU is genuinely used.
2. **C16.** These are ablations of one APF family, not baseline algorithms.
3. **C17.** No figure may contain `assets/` content; all P4 figures plot CSV
   data.
4. **C15.** Collision statistics name their threshold, and P3's scale
   limitation carries over: CPU/CUDA crash parity rests on semantic fixtures,
   not on the scale cells.
5. **Density is a configuration, not a scenario**, and the default shipped
   spacing makes large-N swarms non-interacting. Any claim about behaviour at
   N = 10 000 must state which spacing produced it.
6. **Obstacle coverage falls with N.** Obstacle-term ablation effects at large
   N are diluted, and the `p2-v1` schema cannot support a per-agent restricted
   analysis.
7. **No sensor or estimation layer.** The controller consumes exact state; no
   measurement noise, quantization, or estimation delay is modelled.
8. **Throughput is new evidence** and does not validate C11's N = 1 250.

Measurement added five more:

9. **S1 and S4 are constant by construction.** The completion gate is
   all-or-nothing and never closed in any of the 2 100 runs. No mission-success
   claim of any kind is supported by this campaign; S1 and S4 are diagnostics.
10. **The O(N³) formation assignment is present and unfixed.** Any wall time
    from a scenario containing a formation step is dominated by it, on both
    backends. The ablation and density blocks stop at N = 2 000 for that
    reason, and no per-tick cost may be inferred from block wall times.
11. **Limitation 6's premise is untested, and its conclusion is contradicted.**
    Obstacle-term effects *grew* with N rather than diluting (P-1). The stated
    dilution mechanism cannot be checked under the `p2-v1` schema.
12. **No end-to-end CUDA throughput exists.** `swarm-benchmark` reported the
    GPU backend unavailable on hardware where `drone-sim` used it. Block D's
    throughput evidence is CPU-only, and no CPU/CUDA crossover is claimed,
    derived or implied.
13. **Grid and all-pairs were never compared on outcomes.** All 1 900 mission
    runs in Blocks A-C used the grid search, as did Block D's 200
    scenario-none runs; all-pairs appears only as a throughput axis. The
    §5.3 numerical equivalence check was not performed.

## Provenance note

The Block D benchmark sidecar records `dirty_working_tree = true` at capture
time, at commit `d526fa8`. The mission runs of Blocks A, B and C use the
`p2-metadata-v1` schema, which does not carry that field; their sidecars pin
commits `c603ead`, `5835069` and `3463a28` respectively. The benchmark sweep is
therefore the one artifact in this record whose working tree was not clean when
it was taken, and it is the artifact whose GPU arm is unavailable. No causal
link between those two facts is claimed; both are recorded.
