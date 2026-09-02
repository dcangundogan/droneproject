# P5 end-to-end throughput — CPU and GPU, both backends

Status: **complete.** Task 2 of the P5 implementation plan. This record
supersedes the CPU-only throughput section of P4 Block D
(`docs/evidence/p4-ablation-campaign.md`, "Block D — throughput and telemetry
cost") with a genuine two-backend measurement. Single machine throughout —
hardware recorded in `docs/evidence/p0-baseline.md` and, per run, in the
verbatim sidecars under "Hardware manifest" below; no number in this record
generalizes to other hardware.

Design record: `docs/p4-campaign-design.md` §6.4 (the throughput methodology
statement is binding on this record too; P5 changed no methodology, only the
defect that had prevented the GPU arm from running).

## Why this record exists

P4 Block D's GPU arm returned `status=not_available` at every N in both
sweeps because `swarm-benchmark` could not select the GPU backend at all —
two stale P3-era gates blocked it. Those gates were removed for P5 Task 1,
but the removal was incomplete on its own: `measure_end_to_end_repeat` never
received the requested `BackendKind`, so `--backend gpu` silently measured
the CPU path and wrote `gpu` beside it as a label only. A sweep taken under
that state showed CPU and GPU end-to-end means agreeing within 3% at every
N — a fabricated agreement, since both arms were the same CPU measurement
run twice. That sweep was discarded and never published; no CSV from it
exists in this repository.

Commit `217c7c898cfe9f32840b9822e5c70008f1632419` ("fix(p5): end-to-end
benchmark measures the requested backend") threaded `BackendKind` through
`measure_end_to_end_repeat` so the CUDA arm constructs a real
backend-selected `Simulation` and closes each sample with
`cudaDeviceSynchronize`, and added a regression guard, ctest
`p5_benchmark_cuda_end_to_end_speedup` (`tests/check_p5_benchmark_cuda_speedup.cmake`,
registered in `CMakeLists.txt`), asserting `gpu_mean < 0.9 * cpu_mean` at
N=2000 so this class of mislabelling cannot silently return. That guard is
part of the normal test suite; run `ctest -R p5_benchmark_cuda_end_to_end_speedup`
to re-verify the backends remain distinguishable without trusting any number
quoted in this document.

**This record supersedes P4 Block D's empty GPU arm. The cause was the
removed stub described above — not the hardware.** The RTX 4070 Laptop GPU
was available and used successfully throughout P4 elsewhere (Block A's CUDA
arm, Block E's parity gate); `swarm-benchmark`'s end-to-end path specifically
could not reach it until this fix.

## Provenance

The working tree carried **no uncommitted source changes**: `git status
--short` returned empty immediately before running either sweep, and HEAD
was `217c7c898cfe9f32840b9822e5c70008f1632419` for both runs. Each sweep's
own metadata sidecar nonetheless records `dirty_working_tree: true` with
`git_status_porcelain: "?? docs/evidence/p5-raw/"`. That flag is precise and
correct as written — the output directory the run itself was about to
populate (`docs/evidence/p5-raw/throughput/`) did not exist as a tracked or
committed path at the moment the sidecar was captured, so it shows up as
untracked. It does not indicate a stale or uncommitted *source* change. The
identical artifact appears verbatim in P4 Block D's own sidecar
(`docs/evidence/p4-raw/block-d/benchmark/end-to-end-grid.csv.metadata.json`,
`git_status_porcelain: "?? docs/evidence/p4-raw/block-d/"`), confirming this
is how the instrument always reports its own not-yet-committed output
directory, in both records alike.

## Methodology (design record §6.4, verbatim)

> - End-to-end throughput is measured by `swarm-benchmark --mode
>   end-to-end`, which constructs the real `Simulation`, calls
>   `takeoff(10.0)`, warms up, and times `Simulation::step()`. Each sample
>   advances 0.020 simulated seconds through one control tick and five
>   0.004 s physics substeps.
> - Both backends are timed with `steady_clock`. A CUDA sample ends only
>   after `cudaDeviceSynchronize`, so it is wall time including submission
>   and completion, not CUDA-event kernel time. RTF denominators are
>   therefore unambiguously wall time.
> - Warmups are never included. Repeats reconstruct the whole `Simulation`.
> - Statistics follow the `p1-v1` definitions already fixed in
>   `docs/evidence/p1-measurement-integrity.md`: R-7 interpolated
>   percentiles, `n−1` standard deviation, RTF as `(n · 0.02) / (Σx_i /
>   1000)`.
> - **This measurement does not validate the N=1,250 dispatch threshold**
>   and is not described as a crossover. If a crossover appears in the data
>   it is reported as a new, separately-derived quantity with its own N
>   grid.

## `--seed` does not seed the simulation (methodological fact)

`measure_end_to_end_repeat` calls `simulation_storage.emplace(count, kind,
search)` (CUDA path) or `simulation_storage.emplace(count, search)` (CPU
path); neither passes `options.seed` into the constructor. `drone::Simulation`
therefore always uses its default seed of 42
(`src/sim/simulation.hpp:25-36`) regardless of what `--seed` is given on the
command line. The `--seed 1001` used below reaches the CSV and metadata
sidecar as **run-identity metadata only** — it does not alter initial
conditions.

Consequently, the 10 repeats recorded per cell vary only in timing noise and
in the cost of reconstructing `Simulation` from scratch, not in initial
conditions: every repeat simulates the identical scripted trajectory. This is
not a defect introduced by this task — it is a pre-existing property of
`measure_end_to_end_repeat` documented in
`docs/evidence/p1-measurement-integrity.md` ("`Simulation` has no stochastic
input in this P1 setup... `--seed` is retained in end-to-end rows for run
identity but does not alter the current deterministic initial state") — and
it applies equally to **P4 Block D's CPU arm**, whose record states "seed
1001" under the same misapprehension that repeats differ in more than
timing. Do not read repeat-to-repeat spread in either record as sampling
variance over initial conditions — it is machine timing noise plus
reconstruction cost. Some of that spread is ordinary; some of it is a larger,
unexplained effect concentrated in specific repeats, documented in its own
sections below rather than attributed to a cause here.

## Source CSVs

| File | SHA-256 | Bytes | Rows (excl. header) |
|---|---|---:|---:|
| `end-to-end-grid.csv` | `E597E011CE52012B6A5ED66748CE5F13F7DF23F75E9F2C562E3F8258E67FAF93` | 17,689 | 110 |
| `end-to-end-all-pairs.csv` | `07D0777DE0304EDF51FE2DF9AE1F081C3061E68C88F3B07D2A449D893135B7CA` | 14,622 | 88 |

Both live in `docs/evidence/p5-raw/throughput/`, hashed by
`docs/evidence/p5-raw/throughput/raw-manifest.csv`. Each row is either one of
10 in-process repeats (`repeat` = 1…10, `samples` = 200, `warmup` = 20) or the
`aggregate` row over all 2,000 samples across those repeats. Grid has 5 N ×
2 backends × 11 rows = 110; all-pairs has 4 N × 2 backends × 11 rows = 88.
`status` is `ok` on every one of the 198 rows — **zero** `not_available`
rows in either file, confirmed with
`grep -c not_available end-to-end-grid.csv end-to-end-all-pairs.csv` → `0`,
`0`.

Commands run (identical parameters to P4 Block D for the CPU arm; only the
GPU arm is new):

```
./out/build/windows-cuda/Release/swarm-benchmark.exe --mode end-to-end --backend all --search grid --drones 100,500,1000,2000,10000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-grid.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-grid.csv.metadata.json

./out/build/windows-cuda/Release/swarm-benchmark.exe --mode end-to-end --backend all --search all-pairs --drones 100,500,1000,2000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv.metadata.json
```

N = 10,000 is deliberately absent from the all-pairs sweep: it was not swept
there in P4 Block D either, and all-pairs' N² work makes that cell
uninformative at that size. This is a recorded absence, not an oversight.

## Hardware manifest (verbatim sidecars)

Single machine, both sweeps. Reproduced in full — every field, not a
subset:

`end-to-end-grid.csv.metadata.json`:

```json
{
  "schema_version": "p1-metadata-v1",
  "utc_timestamp": "2026-09-01T07:36:39Z",
  "git_commit": "217c7c898cfe9f32840b9822e5c70008f1632419",
  "dirty_working_tree": "true",
  "git_status_porcelain": "?? docs/evidence/p5-raw/",
  "os": "Windows 10.0.26200",
  "cpu_model": "AMD Ryzen 7 7840HS w/ Radeon 780M Graphics",
  "logical_core_count": "16",
  "gpu_model": "NVIDIA GeForce RTX 4070 Laptop GPU",
  "cuda_toolkit_version": "12.9",
  "cuda_driver_version": "616.56",
  "compiler": "MSVC 19.44.35219.0",
  "cmake_version": "3.29.2",
  "build_preset": "windows-cuda",
  "build_type": "Release",
  "command_line": "C:\\Users\\gundo\\CLionProjects\\droneproject\\out\\build\\windows-cuda\\Release\\swarm-benchmark.exe --mode end-to-end --backend all --search grid --drones 100,500,1000,2000,10000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-grid.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-grid.csv.metadata.json"
}
```

`end-to-end-all-pairs.csv.metadata.json`:

```json
{
  "schema_version": "p1-metadata-v1",
  "utc_timestamp": "2026-09-01T07:37:51Z",
  "git_commit": "217c7c898cfe9f32840b9822e5c70008f1632419",
  "dirty_working_tree": "true",
  "git_status_porcelain": "?? docs/evidence/p5-raw/",
  "os": "Windows 10.0.26200",
  "cpu_model": "AMD Ryzen 7 7840HS w/ Radeon 780M Graphics",
  "logical_core_count": "16",
  "gpu_model": "NVIDIA GeForce RTX 4070 Laptop GPU",
  "cuda_toolkit_version": "12.9",
  "cuda_driver_version": "616.56",
  "compiler": "MSVC 19.44.35219.0",
  "cmake_version": "3.29.2",
  "build_preset": "windows-cuda",
  "build_type": "Release",
  "command_line": "C:\\Users\\gundo\\CLionProjects\\droneproject\\out\\build\\windows-cuda\\Release\\swarm-benchmark.exe --mode end-to-end --backend all --search all-pairs --drones 100,500,1000,2000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv.metadata.json"
}
```

See "Provenance" above for what `dirty_working_tree: true` means here.

## Results — grid search (source: `end-to-end-grid.csv`)

Single machine (see "Hardware manifest" above). Mean, median and standard
deviation over 10 repeats (`aggregate` row, 2,000 pooled samples per cell);
RTF from that same aggregate mean.

| Backend | N | mean ms/step | median ms/step | stddev ms | RTF |
|---|---:|---:|---:|---:|---:|
| cpu | 100 | 0.1093 | 0.1043 | 0.0228 | 182.95 |
| cpu | 500 | 0.6782 | 0.6620 | 0.0856 | 29.49 |
| cpu | 1,000 | 1.5070 | 1.4664 | 0.2359 | 13.27 |
| cpu | 2,000 | 2.8452 | 2.7945 | 0.3963 | 7.03 |
| cpu | 10,000 | 13.7840 | 13.4541 | 1.3060 | 1.45 |
| gpu | 100 | 0.2746 | 0.2593 | 0.0819 | 72.84 |
| gpu | 500 | 0.2661 | 0.2510 | 0.0605 | 75.17 |
| gpu | 1,000 | 0.3167 | 0.3130 | 0.0584 | 63.15 |
| gpu | 2,000 | 0.4104 | 0.3124 | 0.3013 | 48.74 |
| gpu | 10,000 | 0.9356 | 0.8040 | 0.3620 | 21.38 |

**The two gpu rows at N=2,000 and N=10,000 are the published `aggregate`
figure, not the recommended one.** Their large stddev relative to median
(stddev exceeding a third of the mean, median well below the mean) is the
visible symptom of the effect described in "First-repeat effect on the GPU
arm and one CPU cell" below. See "Steady-state figures" for the table
Task 4 must plot instead.

## Results — all-pairs search (source: `end-to-end-all-pairs.csv`)

Single machine (see "Hardware manifest" above). Same statistics, same
convention.

| Backend | N | mean ms/step | median ms/step | stddev ms | RTF |
|---|---:|---:|---:|---:|---:|
| cpu | 100 | 0.0433 | 0.0376 | 0.0105 | 461.68 |
| cpu | 500 | 0.5368 | 0.5217 | 0.0727 | 37.26 |
| cpu | 1,000 | 2.8470 | 2.7474 | 0.7438 | 7.02 |
| cpu | 2,000 | 11.5756 | 10.7874 | 2.0028 | 1.73 |
| gpu | 100 | 0.1365 | 0.1290 | 0.0449 | 146.55 |
| gpu | 500 | 0.1682 | 0.1652 | 0.0335 | 118.93 |
| gpu | 1,000 | 0.4622 | 0.3314 | 0.4127 | 43.27 |
| gpu | 2,000 | 0.6236 | 0.5815 | 0.3720 | 32.07 |

The gpu rows at N=1,000 and N=2,000, and the cpu row at N=1,000, carry the
same caveat as above — see the next two sections and "Steady-state figures".

## First-repeat effect on the GPU arm and one CPU cell — disclosed, cause not determined

Single machine (see "Hardware manifest" above) for every time below. Four
GPU cells show a large, repeat-1-concentrated deviation from the other nine
repeats. Computed directly from the committed CSVs (grid rows from
`end-to-end-grid.csv`, all-pairs rows from `end-to-end-all-pairs.csv`;
repeat means in ms; "ratio" is the larger of the two divided by the
smaller):

| Source | N | repeat 1 mean | repeats 2–10 mean | ratio | published (aggregate) mean / RTF | steady-state (repeats 2–10) mean / RTF |
|---|---:|---:|---:|---:|---:|---:|
| grid | 2,000 | 1.2719 | 0.3147 | 4.04× | 0.4104 / 48.74 | 0.3147 / 63.56 |
| grid | 10,000 | 1.5887 | 0.8630 | 1.84× | 0.9356 / 21.38 | 0.8630 / 23.17 |
| all-pairs | 1,000 | 1.5675 | 0.3394 | 4.62× | 0.4622 / 43.27 | 0.3394 / 58.94 |
| all-pairs | 2,000 | 0.9778 | 0.5842 | 1.67× | 0.6236 / 32.07 | 0.5842 / 34.23 |

**This is not exclusively a GPU effect.** Of the CPU rows at these same
four cells, three show ordinary noise (repeat-1-vs-repeats-2–10 ratios of
1.003×, 1.012× and 1.017× at grid N=2,000, grid N=10,000 and all-pairs
N=2,000 respectively) — but the fourth, CPU all-pairs N=1,000, has a
**1.539× ratio** (repeat 1 mean 1.9170 ms vs. repeats 2–10 mean 2.9504 ms),
comparable in size to two of the four GPU ratios above (1.67×, 1.84×) and
larger than ordinary noise by any measure. That CPU cell is a genuine
counter-example to a GPU-only framing and is analyzed in its own section,
"A separate, smaller effect on the CPU arm at all-pairs N=1,000", below —
read it together with this section rather than treating this one as
GPU-exclusive.

GPU rows at N=100 and N=500 show no comparable effect. The four ratios are
1.03× (grid N=100), 1.11× (grid N=500), 1.05× (all-pairs N=100) and 1.02×
(all-pairs N=500), so the range is **1.02–1.11×**. In three of those four
(grid N=100, grid N=500, all-pairs N=100) repeat 1 runs faster than the
rest; in the fourth, all-pairs N=500, repeat 1 runs **slower** (0.1719 ms
vs. 0.1677 ms, the 1.02× figure). Direction is not consistent even within
this small-N, unaffected group.

**The cause was not determined, and no mechanism is asserted here.** An
earlier internal hypothesis — CUDA context/first-call initialization cost
amortized once per process — does not fit the data and is explicitly
withdrawn:

- If it were a one-time process-level cost, it should appear at the very
  first GPU cell measured in each sweep (N=100), which shows no elevated
  repeat 1 in either sweep (ratios 1.03× and 1.05×).
- The four affected cells do not even share one profile with each other,
  which rules out a single one-time mechanism explaining all of them:
  - **grid N=2,000** is a full, disjoint shift: repeat 1's *minimum* sample
    (1.1287 ms) is higher than every other repeat's 99th percentile (the
    highest of which, across repeats 2–10, is 0.9380 ms) — every single one
    of repeat 1's 200 samples ran slower than 99% of every other repeat's
    samples. This is a sustained regime for the entire repeat, not an
    amortized startup cost.
  - **grid N=10,000** overlaps at the low end (repeat 1's minimum, 0.5939 ms,
    falls inside the range other repeats also reach) but its median
    (1.6008 ms) sits far above the others' typical values — a mixed repeat,
    partly normal-speed, partly elevated.
  - **all-pairs N=1,000** also overlaps at the low end (repeat 1 minimum
    0.3581 ms, within the normal range) yet its *median* (1.4302 ms) exceeds
    the single largest sample recorded in any of the other nine repeats
    (their combined maximum is 1.2112 ms) — more than half of repeat 1's
    samples are slower than the slowest sample seen anywhere else.
  - **all-pairs N=2,000** is a tail spike, not a plateau: repeat 1's median
    (0.6882 ms) is itself elevated — 16.8% above the highest of the other
    nine repeats' medians (those medians span 0.5721–0.5894 ms; base = the
    highest of them, 0.5894 ms) — but that is an excursion of an entirely
    different order from its p95 (5.2344 ms) and max (5.8277 ms), which are
    far beyond anything else recorded (other repeats' combined maximum is
    0.9121 ms). The bulk of repeat 1 therefore sits somewhat above the other
    repeats rather than in a sustained higher regime, while a minority of
    its samples are extreme outliers — a tail spike, not the disjoint shift
    seen at grid N=2,000.

Given at least three distinguishable shapes (full sustained shift, partial
mixed shift, tail spike) across four cells, this record states what was
observed and stops there. It does not claim CUDA context initialization,
thermal throttling, OS scheduling, driver paging, or any other specific
cause, and no such claim should be read into it.

## A separate, smaller effect on the CPU arm at all-pairs N=1,000

Single machine (see "Hardware manifest" above) for every time below. While
checking whether the GPU repeat-1 effect above had any CPU analogue, the
all-pairs N=1,000 CPU cell showed its own anomaly — structurally different
from the GPU one, and smaller. Per-repeat `mean_ms`, cpu, all-pairs, N=1,000
(source: `end-to-end-all-pairs.csv`):

| Repeat | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| mean ms | 1.9170 | 1.9405 | 2.9003 | 3.3327 | 3.1916 | 2.9887 | 3.3435 | 2.8579 | 3.2132 | 2.7850 |

Repeats 1 and 2 cluster low (mean ≈1.92–1.94 ms); repeats 3–10 cluster high
(mean ≈2.79–3.34 ms, pooled mean 3.0766 ms). This is a **two-repeat**
cluster, not a single outlier repeat, so it does not match the "repeat 1
only" shape of the GPU effect above and is reported separately rather than
conflated with it. The cause was not determined here either.

This matters for the steady-state convention adopted below (excluding
repeat 1 only): applying "repeats 2–10" to this specific cell still leaves
repeat 2's low value blended in with the eight high repeats, giving a
pooled steady-state mean of 2.9504 ms — lower than the repeats-3–10-only
mean of 3.0766 ms. Both figures are reported in "Steady-state figures"
below; readers who want this one cell fully isolated from its own anomaly
should use the repeats-3–10 alternative noted there, not the repeats-2–10
column, for **this cell only**.

No other CPU cell in either sweep shows a comparable pattern: excluding this
cell, every other CPU repeat-1-vs-rest ratio falls in 1.00–1.06×. The
largest of these is all-pairs N=100 at 1.057× (repeat 1 faster); grid N=100
(1.032×, repeat 1 faster) also exceeds grid N=500 (1.027×, repeat 1
slower). Direction is mixed and not systematically a "slow start": repeat 1
runs faster than the rest at grid N=100, all-pairs N=100 and all-pairs
N=2,000, and slower at grid N=500, N=1,000, N=2,000, N=10,000 and all-pairs
N=500 — none of these approach the 1.5×+ scale of the all-pairs N=1,000
anomaly above.

## Steady-state figures (repeats 2–10) — what Task 4 must use, and why

The "repeats 2–10" columns below pool the 1,800 samples from repeats 2
through 10 (mean is the equal-weight average of the nine per-repeat means;
stddev is the exact pooled standard deviation computed from each repeat's
own mean, stddev and n=200 via the grouped-variance formula; RTF is
`20 / mean_ms`, matching the design record's RTF definition applied to the
pooled mean). This is **not** a re-run — every number below comes from the
already-committed CSVs.

**Task 4's RTF-vs-N figure must be drawn from the "repeats 2–10" columns
below for the four affected GPU cells (grid N=2,000 and N=10,000; all-pairs
N=1,000 and N=2,000), not from the published aggregate table above.** The
aggregate figures at those four cells fold in the undiagnosed repeat-1
effect described above. Plotted as published, grid GPU RTF reads
72.84 → 75.17 → 63.15 → 48.74 → 21.38, an apparent monotonic decline from
N=1,000 onward. Plotted from steady state it reads
72.59 → 74.41 → 63.17 → **63.56** → 23.17 — flat from N=1,000 to N=2,000,
then falling. The published table would plot an artifact of one contaminated
repeat as if it were a real trend. For the other five **GPU** cells (grid
N=100/500/1,000, all-pairs N=100/500), aggregate and steady-state agree to
within 1.03% of each other (base = aggregate; the largest gap is grid GPU
N=500) and either column may be used. The CPU cells are covered by the next
paragraph and the footnote below the all-pairs table, not by this sentence.

**CPU all-pairs N=1,000 needs separate handling: do not use its
"repeats 2–10" column unmodified either.** Its repeats-2–10 mean (2.9504 ms)
falls between the cell's other two figures: it is 3.63% **above** its own
aggregate (2.8470 ms; base = aggregate), because dropping repeat 1 removes
one of the two low repeats, and still 4.10% **below** the repeats-3–10-only
mean (3.0766 ms; base = repeats-3–10), because repeat 2's low value is still
blended in — see the footnote below the all-pairs table, and "A separate,
smaller effect on the CPU arm at all-pairs N=1,000" above for why. Use the
repeats-3–10-only figure (3.0766 ms / RTF 6.50) for this one cell if the CPU
curve needs to be isolated from its own anomaly.

Single machine (see "Hardware manifest" above) for every figure below.

**Grid** (source: `end-to-end-grid.csv`):

| Backend | N | steady mean ms/step | steady stddev ms | steady RTF | aggregate mean / RTF (for comparison) |
|---|---:|---:|---:|---:|---:|
| cpu | 100 | 0.1097 | 0.0229 | 182.38 | 0.1093 / 182.95 |
| cpu | 500 | 0.6764 | 0.0836 | 29.57 | 0.6782 / 29.49 |
| cpu | 1,000 | 1.5062 | 0.2361 | 13.28 | 1.5070 / 13.27 |
| cpu | 2,000 | 2.8442 | 0.3985 | 7.03 | 2.8452 / 7.03 |
| cpu | 10,000 | 13.7675 | 1.2846 | 1.45 | 13.7840 / 1.45 |
| gpu | 100 | 0.2755 | 0.0839 | 72.59 | 0.2746 / 72.84 |
| gpu | 500 | 0.2688 | 0.0629 | 74.41 | 0.2661 / 75.17 |
| gpu | 1,000 | 0.3166 | 0.0573 | 63.17 | 0.3167 / 63.15 |
| **gpu** | **2,000** | **0.3147** | **0.0892** | **63.56** | 0.4104 / 48.74 |
| **gpu** | **10,000** | **0.8630** | **0.2615** | **23.17** | 0.9356 / 21.38 |

**All-pairs** (source: `end-to-end-all-pairs.csv`):

| Backend | N | steady mean ms/step | steady stddev ms | steady RTF | aggregate mean / RTF (for comparison) |
|---|---:|---:|---:|---:|---:|
| cpu | 100 | 0.0436 | 0.0109 | 459.17 | 0.0433 / 461.68 |
| cpu | 500 | 0.5365 | 0.0736 | 37.28 | 0.5368 / 37.26 |
| cpu | 1,000 | 2.9504\* | 0.7109 | 6.78 | 2.8470 / 7.02 |
| cpu | 2,000 | 11.5953 | 2.0203 | 1.72 | 11.5756 / 1.73 |
| gpu | 100 | 0.1371 | 0.0460 | 145.83 | 0.1365 / 146.55 |
| gpu | 500 | 0.1677 | 0.0330 | 119.23 | 0.1682 / 118.93 |
| **gpu** | **1,000** | **0.3394** | **0.0414** | **58.94** | 0.4622 / 43.27 |
| **gpu** | **2,000** | **0.5842** | **0.0357** | **34.23** | 0.6236 / 32.07 |

\* CPU all-pairs N=1,000: this "repeats 2–10" figure (2.9504 ms) still
contains repeat 2's low value and is 4.10% below the repeats-3–10-only mean
(base = repeats-3–10). The ten per-repeat means behind both figures are
tabulated in "A separate, smaller effect on the CPU arm at all-pairs
N=1,000" above. The repeats-3–10-only alternative is
**3.0766 ms mean, RTF 6.50** — use that figure instead of 2.9504/6.78 if
this one CPU cell needs to be fully isolated from its own anomaly.

Bold rows are the four GPU cells where steady-state and aggregate diverge by
6.3% or more (base = aggregate); use steady-state for those. CPU all-pairs
N=1,000 (marked \*) is not bold, but it is not an "either column" row
either: its two columns diverge by 3.63% (base = aggregate) and neither
should be used unmodified — see the footnote above. Every remaining row
agrees to within 1.03% (base = aggregate) and either column may be used.

## The GPU arm is genuinely separate data, not the mislabelling recurring

Single machine (see "Hardware manifest" above) for every time below. Even
using only the published aggregate figures (before the steady-state
correction above), the two backends are not close to the earlier
mislabelling's signature. At N=2,000 grid, CPU mean is 2.8452 ms against
GPU's 0.4104 ms — CPU is **6.9×** slower, not within a few percent. At
N=10,000 grid, CPU is 13.7840 ms against GPU's 0.9356 ms — CPU is **14.7×**
slower. Using the steady-state figures instead, the gap is even larger: 9.0×
at N=2,000 grid, 16.0× at N=10,000 grid, 8.7–9.1× at N=1,000 all-pairs
(depending on which CPU figure from the footnote above is used), 19.8× at
N=2,000 all-pairs. The gap **widens** with N in every case — the opposite
of what the earlier mislabelling produced, which was near-1.0× agreement at
every N regardless of scale. This directional and self-consistent widening,
computed entirely from the 198 rows in the two committed CSVs, is the
evidence that this is a genuine two-backend measurement. It is corroborated
by ctest `p5_benchmark_cuda_end_to_end_speedup`
(`tests/check_p5_benchmark_cuda_speedup.cmake`), which independently
measures both backends at N=2,000 in one process and fails the build unless
`gpu_mean < 0.9 * cpu_mean` — anyone can re-run it.

GPU is slower than CPU only at N=100 in both sweeps; by N=500 GPU is already
substantially faster — 2.5× at grid (CPU 0.6782 ms vs. GPU 0.2661 ms) and
3.2× at all-pairs (CPU 0.5368 ms vs. GPU 0.1682 ms), not a narrow margin.
The GPU mean itself stays roughly flat from N=100 to N=500 (0.2746 →
0.2661 ms grid; 0.1365 → 0.1682 ms all-pairs) while the CPU mean grows
several-fold over the same interval. This internal pattern — visible
entirely within the committed sweep, without reference to any external
number — is consistent with a roughly fixed per-call dispatch and
synchronization floor on the GPU side that CPU's per-tick cost has already
grown past by N=500. See the crossover section below.

## A crossover appears — and it is explicitly not C11

**This does not validate C11's N=1,250 legacy dispatch threshold.** C11's
value came from a different, simplified `ISwarmBackend` microbenchmark, not
this end-to-end `Simulation` path; see `docs/paper-claims.md` row C11 and
`docs/evidence/p1-measurement-integrity.md`.

That said, a crossover is visible in this data and is reported here as a new,
separately-derived quantity with its own N grid, per the design record's
instruction. Steady-state figures are used below since N=100/500 are
unaffected by the repeat-1 effect (both aggregate and steady-state agree at
those N):

- **Grid search:** at N=100, GPU (0.2755 ms steady) is slower than CPU
  (0.1097 ms steady) — consistent with fixed CUDA dispatch/synchronization
  overhead dominating at this N (see "The GPU arm is genuinely separate
  data" above; no mechanism is asserted beyond that). By N=500, GPU
  (0.2688 ms steady) is already faster than CPU
  (0.6764 ms steady). The crossover therefore falls **between N=100 and
  N=500** for grid search on this machine — **2.5–12.5× lower** than the
  legacy N=1,250 figure (1,250 / 500 = 2.5; 1,250 / 100 = 12.5), and derived
  from a completely different workload (full `Simulation::step()`, not the
  simplified backend microbenchmark).
- **All-pairs search:** the same pattern holds — GPU (0.1371 ms steady) is
  slower than CPU (0.0436 ms steady) at N=100, but faster (0.1677 ms vs
  0.5365 ms, both steady) by N=500. Crossover again falls between N=100 and
  N=500, i.e. the same 2.5–12.5× interval below N=1,250.

This crossover is a new observation about this specific end-to-end path on
this specific machine. It has its own N grid (100/500/1,000/2,000[/10,000
for grid only]), was not bisected further to find an exact threshold, and
must never be cited as validating, replacing, or refining C11's N=1,250
value.

## CPU arm vs. P4 Block D — measured drift, disclosed

P5's CPU arm used the identical command line, N grid, sample/warmup/repeat
counts and seed value as P4 Block D. Re-running the same command does not
reproduce Block D's exact numbers — this is expected (see "`--seed` does not
seed the simulation" above: nothing pins initial conditions, so only
machine-timing noise separates the two runs), but the gap is large enough at
some N that a reader comparing the two published tables deserves to see it
stated rather than discover it unexplained. Single machine, both runs (see
"Hardware manifest" above). Every drift percentage below is
`(P5 − P4) / P4 × 100` — **base = the P4 Block D figure** — computed from
each CSV's full-precision `mean_ms` field, not from the table's own rounded
display values (rounding the operands before dividing changes the
percentage; see the all-pairs N=100 row for a case where it does).

**Grid**, mean ms/step (P4 source: `docs/evidence/p4-raw/block-d/benchmark/end-to-end-grid.csv`;
P5 source: `docs/evidence/p5-raw/throughput/end-to-end-grid.csv`):

| N | P4 Block D | P5 (this record) | Drift |
|---:|---:|---:|---:|
| 100 | 0.133 | 0.1093 | −17.7% |
| 500 | 0.739 | 0.6782 | −8.2% |
| 1,000 | 1.371 | 1.5070 | +9.9% |
| 2,000 | 2.698 | 2.8452 | +5.5% |
| 10,000 | 12.150 | 13.7840 | +13.4% |

**All-pairs**, mean ms/step (P4 source: `docs/evidence/p4-raw/block-d/benchmark/end-to-end-all-pairs.csv`;
P5 source: `docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv`):

| N | P4 Block D | P5 (this record) | Drift |
|---:|---:|---:|---:|
| 100 | 0.039 | 0.0433 | +10.1% |
| 500 | 0.559 | 0.5368 | −4.0% |
| 1,000 | 2.222 | 2.8470 | +28.1% |
| 2,000 | 8.852 | 11.5756 | +30.8% |

(N=100's drift recomputes to +10.1% from the CSVs' full-precision values,
0.039350100 ms → 0.043320400 ms. The displayed table cells are rounded for
readability — the P4 column to three decimal places, the P5 column to four —
so recomputing from those two rounded cells, (0.0433 − 0.039) / 0.039 × 100,
gives a different, incorrect **+11.0%** (base = the rounded P4 cell).
Mixing precisions is worse still: the rounded P4 cell against P5's
full-precision value, (0.0433204 − 0.039) / 0.039 × 100, gives **+11.1%**.
Both are wrong; +10.1% is the figure published above. This is why the
precision of the operands matters, and not only their base.)

The drift is bidirectional (both faster and slower than Block D, depending
on N). Its cause is unexplained — not a methodology change, since both runs
use the same command line and hardware, but no specific mechanism is
identified or claimed here. Grid drift stays within ±17.7% (largest
magnitude, N=100; base = P4 in every case, as above). All-pairs drift is
larger at N=1,000 (+28.1%) and N=2,000 (+30.8%). The N=1,000 figure
plausibly connects to the CPU-side anomaly described above: in this P5 run
eight of that cell's ten repeats sit in the high cluster (2.79–3.34 ms) and
only repeats 1–2 sit low (1.92–1.94 ms), so the eight high repeats dominate
the aggregate — the two low ones pull it down, but not nearly far enough to
offset them — leaving the P5 aggregate above whatever P4's own run happened
to show. This is circumstantial, not proven, since P4 Block D's own
per-repeat CSV was not re-examined for a matching pattern as part of this
task. The N=2,000 figure has no such internal explanation: that cell's P5
repeats are mutually consistent (repeat-1-vs-rest ratio 1.017×, larger over
smaller as elsewhere in this record, with repeat 1 the faster of the two;
no anomaly). Its +30.8% drift from Block D is, like every drift figure in
this section, unexplained — no mechanism is identified or claimed for it
either, consistent with the rest of this record. Both figures are reported
as measured; neither is adjusted or excluded.

## Limitations

- Single machine only (see "Hardware manifest" above, verbatim sidecars);
  no generalization claim, restated at every table above that reports a
  time.
- `--seed` does not affect initial conditions in end-to-end mode (see
  above); repeat spread is machine timing noise plus reconstruction cost,
  not sampling variance over trajectories.
- Repeats are `reconstructed-in-process`, not process-independent, per
  `docs/evidence/p1-measurement-integrity.md`.
- **Four GPU cells (grid N=2,000/10,000; all-pairs N=1,000/2,000) show a
  large, repeat-1-concentrated timing effect whose cause was not
  determined.** Use the steady-state (repeats 2–10) figures for these
  cells, not the published aggregate. See "First-repeat effect on the GPU
  arm and one CPU cell" above.
- **The CPU all-pairs N=1,000 cell shows a separate, smaller, differently
  shaped effect (repeats 1–2 vs. repeats 3–10) whose cause was also not
  determined.** See "A separate, smaller effect on the CPU arm at all-pairs
  N=1,000" above; use the repeats-3–10-only figure (3.0766 ms / RTF 6.50) if
  this cell needs to be isolated from its own anomaly.
- The crossover reported above was not bisected to find a precise N; it is
  bounded only to the (100, 500) interval on each search mode.
- CPU-arm drift against P4 Block D reaches +30.8% at one cell (all-pairs
  N=2,000) with no internal explanation found; see "CPU arm vs. P4 Block D"
  above.
- Grid vs all-pairs numerical equivalence was not re-tested here — that gap,
  noted in P4 Block D, remains open.
