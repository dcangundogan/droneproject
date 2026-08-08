# R6 acceptance evidence

Captured on 2026-08-08 with the Windows CUDA Release build, an RTX 4070
Laptop GPU, 2,000 live CUDA drones, `--camera path:orbit`, 600 frames,
1600x900, and VSync disabled.

| Measurement | Frame CPU p99 |
|---|---:|
| Pre-R6 baseline (`r6-baseline-cuda-2000.csv`) | 0.9511 ms |
| R6 acceptance (`out/r6-profile.csv`) | 0.9869 ms |
| Change | +3.76% |

The R6 limit is a maximum 5% regression. `scripts/r6_acceptance.ps1` passed the
GL-free `[r6]` contracts, real-OpenGL resolution smokes, framebuffer picking
scale checks, and the profiler comparison. The full Debug suite passed 126 test
cases / 107,167 assertions; the CUDA Release suite passed 131 test cases /
111,095 assertions.
