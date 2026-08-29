# P2 Experiment Infrastructure Acceptance

Date: 2026-08-30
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
`drone-sim` and `swarm_tests`, passed 26 targeted P2/retirement tests, executed
six cells (seeds 42, 43, 44 × drone counts 3, 5), validated every artifact and
manifest, aggregated the terminal rows, and confirmed all raw SHA-256 hashes
were unchanged.

All six runs used CPU/grid, scenario `none`, 10.0 s simulated duration, and a
0.25 s requested metrics period. Each run produced 41 ordered rows including
the 0.0 s boundary and exactly one final 10.0 s row. Every manifest reported
`p2-metadata-v1`, raw schema `p2-v1`, status `success`, and zero dropped rows.

Raw CSV SHA-256 values:

- `backend-cpu_n-3_scenario-none_seed-42`: `7d1f5c1f082de4792bf3c7ae16f98782875ed83f1350f3d4096b44702fce421a`
- `backend-cpu_n-3_scenario-none_seed-43`: `d71e8afa7b9a7ba2eeea5f607cc692a667f1999b03ac30a133a0339c91a2f0e4`
- `backend-cpu_n-3_scenario-none_seed-44`: `ac11604c14be0e36dc5f3262cfb0d5684e6cfc8754b5dc5924c10623aba9ea1b`
- `backend-cpu_n-5_scenario-none_seed-42`: `a9b782ec43e93b9723f7e6cecdc3c3aa9dac23ecbd61e03c8012afd2ab7a574b`
- `backend-cpu_n-5_scenario-none_seed-43`: `03e0b39fda73764d7f7cf96fa921e422ba6f657e6e19107ef919908aec8c26b7`
- `backend-cpu_n-5_scenario-none_seed-44`: `7ac3fceca00b5cf5f47aa0a2f99687a3a12f1b9a5341dd0824116ff9793fea9a`

`aggregate.csv` preserves metric-specific status (including exact/limited
minimum separation and scenario completion state) and contains group count,
mean, sample standard deviation, and 95% confidence intervals only for
comparable exact values. The Python fixture suite passed six cases, including
exact-schema and row-width rejection, status preservation, cross-artifact
identity, output-alias rejection, and raw-input immutability checks.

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

- `ctest --preset dev --output-on-failure`: 208/208 passed (GNU 13.2.0 Debug).
- `ctest --preset windows-msvc --output-on-failure`: 208/208 passed (MSVC
  19.44.35219.0 Release).
- `ctest --preset windows-cuda --output-on-failure`: 213/213 passed (MSVC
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
