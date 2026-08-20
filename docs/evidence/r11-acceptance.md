# R11 environment art and quality-preset acceptance

Acceptance was run on 2026-08-19 with the Windows CUDA Release build on the
same RTX 4070 Laptop configuration used by the committed R10 evidence. Capture
and performance modes were run separately so PNG readback did not contaminate
the profiled trials.

## Proven contracts

- Three GL-free `[r11]` cases passed with 22 assertions. They cover the exact
  Low mapping, stable preset ordering, CLI parsing, invalid-value rejection,
  High's 4x-MSAA mapping, and the explicit `--msaa` compatibility override.
- A deterministic one-frame CUDA/OpenGL capture from legacy `--debug --msaa 2`
  and new `--debug --quality low` produced the same SHA-256 digest:
  `21402237594227C5007AD68D157A4A4494AA4812AA9EE67E27DA9C1D9FA202D2`.
- Existing heightmap tests passed 274 assertions in six cases, obstacle
  transform tests passed 43 assertions in eight cases, and obstacle collision
  tests passed nine assertions in two cases. Terrain height sampling, model
  placement, dimensions, bounds, and simulation collisions remain unchanged.
- Real 2,000-drone Low and High captures are
  `r11-low-r7-cuda-2000.png` and `r11-high-art-cuda-2000.png`. High shows
  layered terrain variation, building material/window/roof detail, improved
  ground contact, and aerial perspective without reducing the simulation area.
- The complete developer matrix passed 171/171 tests and the CUDA Release
  matrix passed 176/176 tests.

## Performance

The gate ran ten 600-frame, 1600x900, VSync-off trials with the High preset,
2,000 CUDA drones, and the GCS opened to TELEMETRY. High selects 4x MSAA, 12x
anisotropic filtering, 3x3 PCF, and art level 2. The retained best profile is
`r11-high-cuda-2000.csv`:

| Stage | CPU mean (ms) | CPU p99 (ms) | GPU mean (ms) | GPU p99 (ms) |
|---|---:|---:|---:|---:|
| frame | 0.5958 | 1.0175 | 0.0000 | 0.0000 |
| sim | 0.0342 | 0.2680 | 0.0000 | 0.0000 |
| telemetry readback | 0.0201 | 0.0782 | 0.0000 | 0.0000 |
| telemetry aggregation | 0.4643 | 0.5084 | 0.0000 | 0.0000 |
| pack | 0.1492 | 0.3502 | 0.0000 | 0.0000 |
| shadow | 0.0397 | 0.0745 | 0.0394 | 0.0430 |
| opaque | 0.0755 | 0.1124 | 0.6070 | 0.9411 |
| UI | 0.2574 | 0.6098 | 0.0180 | 0.0225 |
| present | 0.4815 | 1.0030 | 0.0000 | 0.0000 |

The committed R10 frame-p99 baseline is 0.8966 ms. R11 High measured 1.0175
ms, a 13.48% increase and therefore below the 15% limit of 1.0311 ms. The
retained profile reported zero dropped frames.

## Command

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r11_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```
