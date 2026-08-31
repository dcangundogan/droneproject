# P4 ablation and experiment campaign — evidence record

Status: **calibration checkpoint closed under the second 2026-08-31 amendment.**
Blocks A–D are cleared to run and have not yet been attempted.

Design record: `docs/p4-campaign-design.md` (approved 2026-08-30, binding).
Implementation plan: `docs/p4-implementation-plan.md`.

All measurements come from the single machine in
`docs/evidence/p0-baseline.md`, so hardware generalizability is a stated
limitation throughout.

## Blocks recorded so far

| Block | Purpose | Cells | Outcome | Raw |
|---|---|---:|---|---|
| E | Ablation CPU/CUDA parity | 4 | green | `docs/evidence/p4-raw/block-e/` |
| 0 | Calibration probe, 6.0 m | 12 | complete; **halt rule fired** | `docs/evidence/p4-raw/block-0/` |
| 0b | Recalibration, 10.8 m | 10 | complete; **halt rule fired again** | `docs/evidence/p4-raw/block-0b/` |
| A–D | The campaign | — | **not attempted** | — |

Raw CSVs are immutable and are identified by SHA-256 in each block's
`raw-manifest.csv`. Per design record §8.1 the CSVs themselves are not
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

## Superseded decision request

The halt rule has fired twice and the campaign is stopped, as §9.4 requires.
Blocks A–D have not been attempted.

The first halt was a budget overrun with two correctable criteria defects. The
2026-08-31 amendment fixed both defects, moved the density level off the APF
engagement boundary, and removed N = 5 000. The recalibration shows that none
of those three changes addressed the binding constraint: the scenario
completion gate is all-or-nothing and cannot close at swarm scale, so S1 and S4
are constant by construction, and the budget is now worse rather than better.

This needs a decision that is outside what a calibration probe may take.

## Limitations already fixed for this record

- Single machine (`docs/evidence/p0-baseline.md`).
- C16: these are ablations of a single APF controller family, never separate
  baseline algorithms.
- C17: no figure may contain `assets/` content.
- C15: any collision number names the threshold that produced it. The counts
  above are the legacy 0.3 m centre-to-centre trigger.
