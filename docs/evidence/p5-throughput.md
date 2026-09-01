# P5 end-to-end throughput — CPU and GPU, both backends

Status: **complete.** Task 2 of the P5 implementation plan. This record
supersedes the CPU-only throughput section of P4 Block D
(`docs/evidence/p4-ablation-campaign.md`, "Block D — throughput and telemetry
cost") with a genuine two-backend measurement.

Design record: `docs/p4-campaign-design.md` §6.4 (the throughput methodology
statement is binding on this record too; P5 changed no methodology, only the
defect that had prevented the GPU arm from running).

All measurements come from the single machine recorded in
`docs/evidence/p0-baseline.md` — AMD Ryzen 7 7840HS, NVIDIA GeForce RTX 4070
Laptop GPU, CUDA toolkit 12.9, driver 616.56, Windows 10.0.26200, built with
the `windows-cuda` Release preset. **Nothing here generalizes to other
hardware.** Per-run hardware is carried in each sweep's
`p1-metadata-v1` sidecar (`end-to-end-grid.csv.metadata.json`,
`end-to-end-all-pairs.csv.metadata.json`), reproduced in full below.

## Why this record exists

P4 Block D's GPU arm returned `status=not_available` at every N in both
sweeps because `swarm-benchmark` could not select the GPU backend at all —
two stale P3-era gates blocked it. Those gates were removed for P5 Task 1,
but the removal was incomplete on its own: `measure_end_to_end_repeat` never
received the requested `BackendKind`, so `--backend gpu` silently measured
the CPU path and wrote `gpu` beside it as a label only. A sweep taken under
that state showed CPU and GPU end-to-end means agreeing within 3% at every
N — a fabricated agreement, since both arms were the same CPU measurement
run twice. That sweep was discarded and never published.

Commit `217c7c898cfe9f32840b9822e5c70008f1632419` ("fix(p5): end-to-end
benchmark measures the requested backend") threaded `BackendKind` through
`measure_end_to_end_repeat` so the CUDA arm constructs a real
backend-selected `Simulation` and closes each sample with
`cudaDeviceSynchronize`, and added a regression guard
(`p5_benchmark_cuda_end_to_end_speedup`) asserting `gpu_mean < 0.9 *
cpu_mean` at N=2000 so this class of mislabelling cannot silently return.

**This record supersedes P4 Block D's empty GPU arm. The cause was the
removed stub described above — not the hardware.** The RTX 4070 Laptop GPU
was available and used successfully throughout P4 elsewhere (Block A's CUDA
arm, Block E's parity gate); `swarm-benchmark`'s end-to-end path specifically
could not reach it until this fix.

## Provenance

Working tree was verified clean with `git status --short` (empty output)
immediately before running either sweep. HEAD was
`217c7c898cfe9f32840b9822e5c70008f1632419` for both runs. Each sweep's
metadata sidecar nonetheless reports `dirty_working_tree: true` with
`git_status_porcelain: "?? docs/evidence/p5-raw/"` — this is the output
directory itself, created moments before the benchmark process started and
not yet committed at capture time (`raw-manifest.csv` and this document did
not exist yet either). It is not a stale or uncommitted source change. The
same artifact appears verbatim in P4 Block D's own sidecar
(`docs/evidence/p4-raw/block-d/benchmark/end-to-end-grid.csv.metadata.json`,
`git_status_porcelain: "?? docs/evidence/p4-raw/block-d/"`), confirming this
is how the instrument always reports its own not-yet-committed output, not a
provenance defect specific to either record.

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
1001" under the same misapprehension that repeats differ in more than timing.
Do not read repeat-to-repeat spread in either record as sampling variance
over initial conditions; it is timing noise (OS scheduling, thermal state,
first-CUDA-call warm-up inside a repeat) plus reconstruction cost only.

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

## Results — grid search, mean over 10 repeats (`aggregate` row, 2,000 samples)

| Backend | N | mean ms/step | RTF |
|---|---:|---:|---:|
| cpu | 100 | 0.1093 | 182.95 |
| cpu | 500 | 0.6782 | 29.49 |
| cpu | 1,000 | 1.5070 | 13.27 |
| cpu | 2,000 | 2.8452 | 7.03 |
| cpu | 10,000 | 13.7840 | 1.45 |
| gpu | 100 | 0.2746 | 72.84 |
| gpu | 500 | 0.2661 | 75.17 |
| gpu | 1,000 | 0.3167 | 63.15 |
| gpu | 2,000 | 0.4104 | 48.74 |
| gpu | 10,000 | 0.9356 | 21.38 |

## Results — all-pairs search, mean over 10 repeats (`aggregate` row, 2,000 samples)

| Backend | N | mean ms/step | RTF |
|---|---:|---:|---:|
| cpu | 100 | 0.0433 | 461.68 |
| cpu | 500 | 0.5368 | 37.26 |
| cpu | 1,000 | 2.8470 | 7.02 |
| cpu | 2,000 | 11.5756 | 1.73 |
| gpu | 100 | 0.1365 | 146.55 |
| gpu | 500 | 0.1682 | 118.93 |
| gpu | 1,000 | 0.4622 | 43.27 |
| gpu | 2,000 | 0.6236 | 32.07 |

## The GPU arm is genuinely separate data, not the mislabelling recurring

At N=2,000 grid, CPU mean is 2.8452 ms against GPU's 0.4104 ms — CPU is
**6.9×** slower, not within a few percent. At N=10,000 grid, CPU is 13.7840 ms
against GPU's 0.9356 ms — CPU is **14.7×** slower. This is the same order of
magnitude as the independent single-cell verification taken before this sweep
(N=2,000, seed 7777, 100 samples, 3 repeats: cpu 2.4448 ms/RTF 8.18, gpu
0.2555 ms/RTF 78.31, ≈9.6×) and as the regression guard added in
`217c7c8` (cpu 2.4874 ms vs gpu 0.2604 ms, ≈9.5×, both measured on this
machine). The gap widens with N in every case, which is the opposite of what
the earlier mislabelling produced (near-1.0× agreement at every N). GPU means
at N=100 and N=500 in the grid sweep are noticeably higher than the earlier
spot checks at N=2,000+ (see below) — this reflects genuine end-to-end
dispatch and synchronization overhead dominating at small N, not measurement
error.

## A crossover appears — and it is explicitly not C11

**This does not validate C11's N=1,250 legacy dispatch threshold.** C11's
value came from a different, simplified `ISwarmBackend` microbenchmark, not
this end-to-end `Simulation` path; see `docs/paper-claims.md` row C11 and
`docs/evidence/p1-measurement-integrity.md`.

That said, a crossover is visible in this data and is reported here as a new,
separately-derived quantity with its own N grid, per the design record's
instruction:

- **Grid search:** at N=100, GPU (0.2746 ms) is slower than CPU (0.1093 ms) —
  fixed CUDA dispatch/synchronization overhead dominates. By N=500, GPU
  (0.2661 ms) is already faster than CPU (0.6782 ms). The crossover therefore
  falls **between N=100 and N=500** for grid search on this machine — roughly
  two to twelve times lower than the legacy N=1,250 figure, and derived from
  a completely different workload (full `Simulation::step()`, not the
  simplified backend microbenchmark).
- **All-pairs search:** the same pattern holds — GPU (0.1365 ms) is slower
  than CPU (0.0433 ms) at N=100, but faster (0.1682 ms vs 0.5368 ms) by
  N=500. Crossover again falls between N=100 and N=500.

This crossover is a new observation about this specific end-to-end path on
this specific machine. It has its own N grid (100/500/1,000/2,000[/10,000 for
grid only]), was not bisected further to find an exact threshold, and must
never be cited as validating, replacing, or refining C11's N=1,250 value.

## Limitations

- Single machine only (see hardware manifest above); no generalization claim.
- `--seed` does not affect initial conditions in end-to-end mode (see above);
  repeat spread is timing noise plus reconstruction cost, not sampling
  variance over trajectories.
- Repeats are `reconstructed-in-process`, not process-independent, per
  `docs/evidence/p1-measurement-integrity.md`.
- The crossover reported above was not bisected to find a precise N; it is
  bounded only to the (100, 500) interval on each search mode.
- Grid vs all-pairs numerical equivalence was not re-tested here — that gap,
  noted in P4 Block D, remains open.
