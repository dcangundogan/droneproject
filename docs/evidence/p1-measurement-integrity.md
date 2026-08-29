# P1 measurement-integrity acceptance

Day 2 / publication P1 of the seven-day MDPI *Drones* sprint. The primary
requirements are in the P1 section of
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`.

- **Date:** 2026-08-22
- **Baseline commit:** `0ed38a22dbe99ea4a9de2e05d9295c02b72f046f`
- **Baseline working tree:** dirty with the complete uncommitted P0 change set
  and the two roadmap files that predated P0; `git status`, `git diff --stat`,
  `git diff --name-status`, and the last eight commits were inspected before P1.
- **Repository actions:** nothing was stashed, reset, reverted, committed,
  tagged, pushed, released, submitted as a PR, or deposited to Zenodo.

## Pre-edit baseline

The P0/user working tree listed in `docs/evidence/p0-publication-hygiene.md` was
preserved. Before the first P1 edit:

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure

cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

| Matrix | Pre-edit result |
|---|---:|
| `dev` CPU-only | 173/173 passed in 52.40 s |
| `windows-cuda` | 178/178 passed in 8.06 s |

No applicable `AGENTS.md` file exists in the repository.

## Old benchmark semantics

The old `bench/backend_benchmark.cpp` was compiled only inside the CUDA CMake
block and refused to start without a CUDA runtime device. It measured one
continuing `ISwarmBackend` workload with:

```text
build_neighbors()
compute_control(0.02)
integrate(0.02)
```

It used ten warmups and 100 sequential samples, a fixed seed-42 initialization,
CPU `steady_clock` timing, CUDA-event GPU timing, and a lower-index percentile
without interpolation. It reported only median and p99. Its five-column CSV had
no schema version, mode, repeat identity, RTF, status, commit, command line, or
hardware manifest. The N=1250 dispatch constant came from this simplified
backend workload on one machine. It was never an end-to-end CPU/CUDA crossover.

## New benchmark semantics

### `backend`

This is the comparable simplified `ISwarmBackend` microbenchmark. CPU and CUDA
both execute exactly one neighbor build, one `compute_control(0.02)`, and one
`integrate(0.02)` per sample. Each measured sample advances **0.02 simulated
seconds**. Seed 42 retains the pinned NumPy PCG64 workload initialization;
other seeds use one documented deterministic native SplitMix64 stream on both
backends.

This workload does not use `PhysicsEngine`, obstacle SDF avoidance, formations,
missions, or the authoritative application facade. It is not equivalent to
`Simulation::step()` and must not be described as such.

Both CPU and CUDA are timed with `steady_clock`. A CUDA sample ends only after
`cudaDeviceSynchronize`, so its duration is wall time including submission and
completion rather than CUDA-event kernel time. This choice makes the RTF
denominator unambiguously wall time and is one reason old and new GPU numbers
are not directly comparable.

### `end-to-end`

CPU end-to-end constructs the real `Simulation`, calls `takeoff(10.0)`, warms
up through `Simulation::step()`, and times subsequent calls to the same method.
Each call advances one 0.02 s control tick and five 0.004 s `PhysicsEngine`
substeps, for **0.02 simulated seconds per sample**.

CUDA end-to-end is `not_available` until P3 establishes semantic parity. An
explicit `--backend gpu` request exits 2 with a diagnostic. `--backend all`
runs CPU and writes a GPU row with `status=not_available`; it never substitutes
the simplified backend workload.

`Simulation` has no stochastic input in this P1 setup. `--seed` is retained in
end-to-end rows for run identity but does not alter the current deterministic
initial state; connecting the application seed is P2 scope. This limitation is
explicit so the field is not misread as a stochastic end-to-end replicate.

### Repeats

Every in-process repeat reconstructs the complete backend or `Simulation`
object, reapplies setup, and performs its own warmups. Sequential samples within
one repeat are not called independent experiments. The executable's repeats are
also labelled `reconstructed-in-process`, not process-independent. Publication
campaigns that require process-level independence must invoke the executable in
separate processes and aggregate only after all processes finish.

## Statistical definitions

For sample wall times `x_i` in milliseconds:

- mean: `sum(x_i) / n`;
- median, p95, p99: R-7 linear interpolation, `h=(n-1)p`, interpolating between
  the surrounding zero-based order statistics;
- sample standard deviation: `sqrt(sum((x_i-mean)^2)/(n-1))`, with zero for one
  sample;
- minimum and maximum: smallest and largest sample;
- RTF: `(n * simulated_seconds_per_sample) / (sum(x_i) / 1000)`.

The aggregate row summarizes the concatenation of every measured sample across
reconstructed repeats. Warmups are never included. Hand-calculated unit cases
cover mean, odd/even median, p95, p99, sample standard deviation, and RTF.

## CSV schema

Stable schema version: `p1-v1`.

```text
schema_version,mode,backend,search,drones,seed,repeat,samples,warmup,simulated_seconds_per_sample,mean_ms,median_ms,p95_ms,p99_ms,stddev_ms,min_ms,max_ms,rtf,status
```

`repeat` is `1..N` for retained repeat rows and `aggregate` for the aggregate.
Successful measured rows use `status=ok`. Unsupported cells use
`status=not_available` and the unavailable numeric fields contain the literal
`unavailable`, never a guessed value.

Scratch examples generated by the verification commands (ignored build output,
not retained publication evidence) are:

| Path | Contents |
|---|---|
| `out/p1-cpu-backend.csv` | CPU Debug backend, grid and all-pairs, N=25/100 |
| `out/p1-cpu-backend.metadata.json` | CPU-only manifest |
| `out/p1-cpu-end-to-end.csv` | CPU Debug end-to-end plus explicit unavailable GPU row |
| `out/p1-cpu-end-to-end.metadata.json` | CPU-only manifest |
| `out/p1-cpu-only-backend-release.csv` | CPU-only MSVC Release backend smoke, N=100/1000 |
| `out/p1-cpu-only-backend-release.metadata.json` | CPU-only MSVC Release manifest |
| `out/p1-cpu-end-to-end-release.csv` | CPU-only MSVC Release end-to-end smoke, N=100/1000 |
| `out/p1-cpu-end-to-end-release.metadata.json` | CPU-only MSVC Release end-to-end manifest |
| `out/p1-cpu-only-metadata-probe.csv` | Final CPU-only seed-7 metadata probe |
| `out/p1-cpu-only-metadata-probe.metadata.json` | CPU-only manifest with GPU/driver probe independent of CUDA compilation |
| `out/p1-cuda-backend.csv` | MSVC Release CPU/CUDA comparable backend smoke, N=100/1000 |
| `out/p1-cuda-backend.metadata.json` | CUDA manifest |
| `out/p1-modes-release-combined.png` | Combined mode-labelled Release plot |
| `out/p1-historical-compat.png` | Historical five-column compatibility plot |

These smoke timings validate measurement plumbing; they are not the Day 6
experiment campaign and do not establish a general real-time boundary.

## Metadata sidecar

Stable schema version: `p1-metadata-v1`. A `--csv` path automatically produces
`<csv-path>.metadata.json` unless `--metadata` supplies another path. The file
records UTC timestamp, current Git commit, dirty flag and full porcelain status,
runtime OS version, CPUID CPU model, logical core count, CUDA GPU model when
available, toolkit and NVIDIA display-driver versions, compiler, CMake, preset,
build type, and the exact Windows process command line. Failed probes are
written as `unavailable`.

GPU model and NVIDIA driver probes use `nvidia-smi` as a fallback even in a
CPU-only build. The final CPU-only probe therefore recorded the installed RTX
4070 Laptop GPU and driver 610.74 while correctly recording the build's CUDA
toolkit version as `unavailable`.

Example from the CUDA smoke on this machine:

```json
{
  "schema_version": "p1-metadata-v1",
  "git_commit": "0ed38a22dbe99ea4a9de2e05d9295c02b72f046f",
  "dirty_working_tree": "true",
  "os": "Windows 10.0.26200",
  "cpu_model": "AMD Ryzen 7 7840HS w/ Radeon 780M Graphics",
  "logical_core_count": "16",
  "gpu_model": "NVIDIA GeForce RTX 4070 Laptop GPU",
  "cuda_toolkit_version": "12.9",
  "cuda_driver_version": "610.74",
  "compiler": "MSVC 19.44.35219.0",
  "cmake_version": "3.29.2",
  "build_preset": "windows-cuda",
  "build_type": "Release"
}
```

## Build, test, smoke, and plotting commands

Targeted statistics and mode checks:

```powershell
cmake --preset dev
cmake --build --preset dev --target swarm-benchmark swarm_tests
.\out\build\dev\swarm_tests.exe "[p1][benchmark]"
```

Result: 11 assertions in five statistical test cases passed.

CPU-only backend and end-to-end smoke:

```powershell
.\out\build\dev\swarm-benchmark.exe `
  --mode backend --backend cpu --search all --drones 25,100 `
  --samples 5 --warmup 2 --repeats 2 --seed 42 `
  --csv .\out\p1-cpu-backend.csv `
  --metadata .\out\p1-cpu-backend.metadata.json

.\out\build\dev\swarm-benchmark.exe `
  --mode end-to-end --backend all --search grid --drones 25 `
  --samples 5 --warmup 2 --repeats 2 --seed 42 `
  --csv .\out\p1-cpu-end-to-end.csv `
  --metadata .\out\p1-cpu-end-to-end.metadata.json
```

Both commands exited 0. The second wrote the CUDA cell as `not_available`.
Requesting `--mode backend --backend gpu` from the CPU-only executable exited 2
with `this CPU-only build has DRONE_ENABLE_CUDA=OFF`.

The final CPU-only MSVC Release smoke used the standalone `windows-msvc`
preset and both searches for backend mode:

```powershell
.\out\build\windows-msvc\Release\swarm-benchmark.exe `
  --mode backend --backend cpu --search all --drones 100,1000 `
  --samples 10 --warmup 3 --repeats 2 --seed 42 `
  --csv .\out\p1-cpu-only-backend-release.csv `
  --metadata .\out\p1-cpu-only-backend-release.metadata.json

.\out\build\windows-msvc\Release\swarm-benchmark.exe `
  --mode end-to-end --backend cpu --search grid --drones 100,1000 `
  --samples 10 --warmup 3 --repeats 2 --seed 42 `
  --csv .\out\p1-cpu-end-to-end-release.csv `
  --metadata .\out\p1-cpu-end-to-end-release.metadata.json
```

Both commands exited 0. The end-to-end aggregate was 0.1364 ms mean and
RTF 146.68 at N=100, and 1.6452 ms mean and RTF 12.16 at N=1000. These are
small smoke runs, not manuscript performance evidence.

CUDA backend smoke:

```powershell
.\out\build\windows-cuda\Release\swarm-benchmark.exe `
  --mode backend --backend all --search all --drones 100,1000 `
  --samples 10 --warmup 3 --repeats 2 --seed 42 `
  --csv .\out\p1-cuda-backend.csv `
  --metadata .\out\p1-cuda-backend.metadata.json
```

Result: all CPU and CUDA rows completed with `status=ok`. For the grid search,
the N=100 CUDA aggregate had mean 0.1038 ms, median 0.1033 ms, p95 0.1494 ms,
p99 0.1532 ms, sample standard deviation 0.0202 ms, and RTF 192.59. The N=1000
CUDA aggregate had mean 0.1398 ms, median 0.1256 ms, p95 0.1929 ms, p99
0.2076 ms, sample standard deviation 0.0276 ms, and RTF 143.04. All-pairs also
completed at both sizes. These values include a wall synchronization per sample
and are smoke results, not replacement crossover evidence.

CUDA end-to-end rejection:

```powershell
.\out\build\windows-cuda\Release\swarm-benchmark.exe `
  --mode end-to-end --backend gpu --search grid --drones 25 `
  --samples 1 --warmup 0 --repeats 1
```

Result: exit 2 with `CUDA end-to-end mode is not available until P3 establishes
semantic parity`.

Plot checks:

```powershell
python .\benchmark\plot_results.py `
  .\out\p1-cpu-only-backend-release.csv `
  .\out\p1-cpu-end-to-end-release.csv `
  .\out\p1-cuda-backend.csv `
  --output .\out\p1-modes-release-combined.png

python .\benchmark\plot_results.py .\out\phase7-benchmark.csv `
  --output .\out\p1-historical-compat.png
```

Both exited 0. The combined plot uses different line styles and labels for
`backend` and `end-to-end`; the historical file is labelled
`backend-historical`.

## Post-edit build and test matrix

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure

cmake --preset windows-msvc
cmake --build --preset windows-msvc
ctest --preset windows-msvc --output-on-failure

$env:PATH = "C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.9\bin;" + $env:PATH
$env:INCLUDE = "C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.9\include"
$env:LIB = "C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.9\lib\x64"
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

| Matrix | Post-edit result |
|---|---:|
| `dev` CPU-only | 180/180 passed in 51.40 s |
| `windows-msvc` CPU-only | 180/180 passed in 7.01 s |
| `windows-cuda` | 185/185 passed in 7.78 s |

The `windows-msvc` build was configured from a clean generated build directory;
the first dependency fetch was retried with approved network access after the
sandboxed attempt could not resolve GitHub. No source or retained evidence was
removed. The CUDA matrix compiled and ran on the local RTX 4070 Laptop GPU.

## CI separation

The ordinary Windows/Linux matrix now compiles and runs the CPU-only benchmark
smoke through CTest. A hosted Windows job installs the CUDA toolkit and compiles
CUDA targets without executing them; its name explicitly says that it makes no
GPU runtime claim. CUDA runtime tests and a GPU benchmark smoke are a separate,
opt-in `workflow_dispatch` job restricted to a labelled real-GPU self-hosted
runner. That optional job is absent from normal push/PR checks, so unavailable
self-hosted hardware cannot permanently block ordinary CI.

## Why old and new numbers are not directly comparable

1. Old CUDA timings were CUDA-event device durations; P1 uses wall time through
   device completion so RTF has the required wall denominator.
2. Old percentiles selected a lower order-statistic index; P1 uses R-7 linear
   interpolation.
3. Old runs had one continuing workload and no reconstructed repeat rows; P1
   resets the complete workload for every repeat and retains all repeat rows.
4. Old output omitted mean, p95, sample deviation, extrema, RTF, status, mode,
   command, commit, dirty state, and hardware/toolchain metadata.
5. Backend and end-to-end modes are different workloads even though each sample
   advances 0.02 simulated seconds. Their numeric values must never be pooled.

The historical CSVs and the N=1250 threshold remain unchanged for provenance.
P1 corrects current wording rather than rewriting historical evidence.

## R11 scheduling-jitter status

The retained 2026-08-19 R11 evidence still passes its historical 15% gate. The
Day 1 re-run on 2026-08-22 still stands as a real open failure: best-of-ten
frame p99 was 1.1484 ms against the 1.0311 ms limit, and the unmodified-HUD
control also failed at 1.0997 ms. Correctness contracts passed and every
constituent stage remained at or below its threshold; the result points to host
scheduling jitter but is not hidden or rewritten.

A fresh full performance rerun was not performed during P1 because the machine
was not idle: CLion, Discord, Opera, peripheral services, and the active agent
session were running, and none are safe to terminate without permission. No
user-owned application was closed. A quiet-machine rerun remains useful, and
must go to a scratch directory rather than overwrite retained evidence.

## Unresolved limitations

- In-process reconstructed repeats are not process-independent experiments.
- The end-to-end P1 setup has no stochastic input; its seed is traceability
  metadata until P2 connects application seeding.
- CUDA end-to-end is unavailable until P3; no end-to-end CPU/CUDA crossover can
  be measured in P1.
- GPU wall time intentionally includes per-sample synchronization and therefore
  is not a pure-kernel throughput measurement.
- The smoke sample/repeat counts are intentionally small and not suitable for
  manuscript performance claims.
- Measurements remain from one laptop; hardware generalizability is untested.
- The R11 best-of-ten performance gate remains vulnerable to host scheduling
  noise and remains open; P1 does not relax or replace its historical limit.
