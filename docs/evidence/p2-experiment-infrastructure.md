# P2 Experiment Infrastructure Acceptance

Date: 2026-08-26  
Result: PASS

## Scope and boundary

P2 provides deterministic exact-duration runs, bounded metrics capture,
reproducibility manifests, process-isolated parameter matrices, and immutable
offline aggregation. This evidence validates the experiment plumbing. The
retained six-run sample is intentionally small and is not publication evidence,
a performance benchmark, or a claim of CPU/CUDA feature parity; P3 remains the
gate for that parity claim.

## Acceptance command

```powershell
cmd.exe /d /c "set PATH=& powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts\p2_acceptance.ps1 -Preset windows-msvc -OutputRoot docs\evidence\p2-sample"
```

The normalized child environment avoids the host's duplicate `PATH`/`Path`
entries while leaving the machine configuration unchanged. The gate built
`drone-sim` and `swarm_tests`, passed 21 targeted P2/retirement tests, executed
six cells (seeds 42, 43, 44 × drone counts 3, 5), validated every artifact and
manifest, aggregated the terminal rows, and confirmed all raw SHA-256 hashes
were unchanged.

All six runs used CPU/grid, scenario `none`, 10.0 s simulated duration, and a
0.25 s requested metrics period. Each run produced 41 ordered rows including
the 0.0 s boundary and exactly one final 10.0 s row. Every manifest reported
`p2-metadata-v1`, raw schema `p2-v1`, status `success`, and zero dropped rows.

Raw CSV SHA-256 values:

- `backend-cpu_n-3_scenario-none_seed-42`: `92f3031a5369f1bc83eee971da2609ffe554b819d085c3a7c95d3285fb0ec0c2`
- `backend-cpu_n-3_scenario-none_seed-43`: `d77e5fc0e0e1f2a2e19e37f7b9da60cd75b411d7203dfd2982f9e1a1015a0fc2`
- `backend-cpu_n-3_scenario-none_seed-44`: `9eb86ef9dec8d07e8878f04b2521445a343caf744f90a6ba0974830145931b33`
- `backend-cpu_n-5_scenario-none_seed-42`: `5f21fdd7371c19bf64e966dd24ed36d617e5c60859810cdfc10c1391e950d711`
- `backend-cpu_n-5_scenario-none_seed-43`: `3cb287fe3d13c0a7a2c81400d81479efbb026946bc8b505335b0d6f9e4da438e`
- `backend-cpu_n-5_scenario-none_seed-44`: `cd8353925e3bb5972d3d76272c835da8552c74b9053c9675ec55edd1125e86f0`

`aggregate.csv` contains explicit per-run success/unavailable records plus
group count, mean, sample standard deviation, and 95% confidence intervals.
The Python fixture suite passed two cases, including malformed-schema and
raw-input immutability checks.

## Determinism and hot-path contract

- Two independent seed-42 integration runs produced byte-identical CSV files;
  seed 7 produced a different file.
- Seed 42 preserves the previous spawn coordinates and all golden/parity traces.
- Non-42 seeds are repeatable and retain obstacle clearance and safe initial
  separation.
- The combined warmed `OperationsMonitor::update` plus
  `MetricsRecorder::sample` allocation probe reported zero heap allocations.
- Queue saturation and writer-open failure tests prove bounded failure rather
  than simulation-thread blocking or exception propagation.

## Regression matrices

- `ctest --preset dev --output-on-failure`: 194/194 passed (GNU 13.2.0 Debug).
- `ctest --preset windows-msvc --output-on-failure`: 194/194 passed (MSVC
  19.44.35219.0 Release).
- `ctest --preset windows-cuda --output-on-failure`: 199/199 passed (MSVC
  19.44.35219.0, NVCC/CUDA 12.9.86, SM 8.6/8.9 Release).
- Existing CPU/Python parity cases retained their prior RMS tolerances; no
  seed-42 golden fixture changed.

A separate GPU smoke run used an NVIDIA GeForce RTX 4070 Laptop GPU, CUDA
runtime 12.9, driver API 13.3, three drones, seed 42, grid search, and 0.04 s
duration. It wrote five ordered rows at requested 0.01 s boundaries, ended at
exactly 0.04 s actual state time, reported zero drops, and produced a successful
CUDA manifest. Scripted CUDA scenarios remain intentionally prohibited until
P3 supplies controller/obstacle/crash feature parity.

## Retained artifacts

- `docs/evidence/p2-sample/index.csv`: six process results and artifact paths.
- `docs/evidence/p2-sample/backend-*/metrics.csv`: immutable raw `p2-v1` rows.
- `docs/evidence/p2-sample/backend-*/metrics.csv.metadata.json`: run manifests.
- `docs/evidence/p2-sample/backend-*/stdout.log` and `stderr.log`: per-cell logs.
- `docs/evidence/p2-sample/aggregate.csv`: separate long-form aggregation.

The manifest records the source revision/status present when each process
starts. Because the acceptance outputs themselves are retained in the same
working tree, later cells correctly report those newly created files as dirty;
this is provenance, not a failed acceptance condition.
