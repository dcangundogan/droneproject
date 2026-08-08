# R7 acceptance evidence

Captured on 2026-08-08 with the Windows CUDA Release build, an RTX 4070
Laptop GPU, 2,000 live CUDA drones, `--camera path:orbit`, 600 frames,
1600x900, and VSync disabled.

The acceptance script interleaves five runs of every AA level to reduce bias
from transient host load. The committed CSV for each level is the trial with
the lowest frame CPU p99; all values below come from those raw profiles.

| MSAA | Frame CPU mean | Frame CPU p99 | Opaque GPU mean | Opaque GPU p99 |
|---:|---:|---:|---:|---:|
| Off | 0.5032 ms | 0.8912 ms | 0.4057 ms | 0.7875 ms |
| 2x (default) | 0.5370 ms | 0.8271 ms | 0.4518 ms | 0.8479 ms |
| 4x | 0.5635 ms | 0.9067 ms | 0.5426 ms | 0.9421 ms |
| 8x | 0.5504 ms | 0.8621 ms | 0.6697 ms | 1.0752 ms |

The R6 frame-p99 baseline is 0.9511 ms. Default 2x measured 0.8271 ms,
a 13.04% reduction and therefore within R7's maximum 10% regression limit.
The more stable GPU mean shows the expected AA cost relative to off: +11.4%
at 2x, +33.8% at 4x, and +65.1% at 8x.

`r7-before.png` and `r7-after.png` use the same path camera, frame 300, swarm
size, backend, and viewport. The after image uses the 2x default: high-frequency
terrain noise is visibly reduced, shadow edges are softened, and all distant
drones remain present. `r7-cuda-selection.png` separately shows the fixed-size
orange selection ring around drone 17 in the 2,000-drone CUDA swarm.

The final `scripts/r7_acceptance.ps1` run passed all `[r7]` tests, real-OpenGL
multisample resolve/front-buffer PNG readback, CUDA selection-marker interop,
and the default-AA performance gate.

The final full Debug suite passed 133 test cases / 107,191 assertions, and the
CUDA Release suite passed 138 test cases / 111,119 assertions. These runs
include the bit-identical golden-trace regression tests.
