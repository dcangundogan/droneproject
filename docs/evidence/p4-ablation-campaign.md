# P4 ablation and experiment campaign — evidence record

Status: **halted at the calibration checkpoint.** Blocks A–D have not run.

Design record: `docs/p4-campaign-design.md` (approved 2026-08-30, binding).
Implementation plan: `docs/p4-implementation-plan.md`.

All measurements come from the single machine in
`docs/evidence/p0-baseline.md`, so hardware generalizability is a stated
limitation throughout.

## Blocks recorded so far

| Block | Purpose | Cells | Outcome | Raw |
|---|---|---:|---|---|
| E | Ablation CPU/CUDA parity | 4 | green | `docs/evidence/p4-raw/block-e/` |
| 0 | Calibration probe | 12 | complete; **halt rule fired** | `docs/evidence/p4-raw/block-0/` |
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

## Decision required

The halt rule has fired and the campaign is stopped, as §9.4 requires. Blocks
A–D have not been attempted. Nothing here changes a criterion, a bound, a seed
set, or a statistical method; those remain as approved.

## Limitations already fixed for this record

- Single machine (`docs/evidence/p0-baseline.md`).
- C16: these are ablations of a single APF controller family, never separate
  baseline algorithms.
- C17: no figure may contain `assets/` content.
- C15: any collision number names the threshold that produced it. The counts
  above are the legacy 0.3 m centre-to-centre trigger.
