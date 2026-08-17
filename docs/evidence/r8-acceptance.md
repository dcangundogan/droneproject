# R8 acceptance evidence

Captured on 2026-08-17 with the Windows CUDA Release build, an RTX 4070
Laptop GPU, 2,000 live CUDA drones, `--camera path:orbit`, 600 frames,
1600x900, 2x MSAA, the GCS open, and VSync disabled.

The final acceptance run took the lowest frame CPU p99 from five trials. The
committed raw profile is `r8-gcs-cuda-2000.csv`.

| Measurement | Frame CPU mean | Frame CPU p99 | UI CPU mean | UI CPU p99 |
|---|---:|---:|---:|---:|
| R7 2x baseline | 0.5370 ms | 0.8271 ms | 0.2323 ms | 0.4045 ms |
| R8 GCS open | 0.5773 ms | 0.8795 ms | 0.2693 ms | 0.4733 ms |

R8 is 6.34% above the R7 frame-p99 baseline, within the maximum 10% regression
limit. No frames were dropped in the preserved trial.

`r8-gcs-command.png` records a real CPU-live session where a hold command
targeted the shared selection and reached `COMPLETED`. `r8-gcs-cuda-2000.png`
records the CUDA inspection path with the GCS open, drone 17 selected in both
the scene and Drone Detail, and state-changing controls explicitly disabled as
requiring the CPU live backend.

The acceptance script passed 12 `[r8]` cases / 346 assertions, the direct UI
state-mutation guard, both real-OpenGL screenshots, scripted command completion,
and the performance gate. The final full Debug suite passed 145 cases / 107,537
assertions; the CUDA Release suite passed 150 cases / 111,465 assertions. All
legacy golden-trace RMS values remained exactly unchanged from R7.
