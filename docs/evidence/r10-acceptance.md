# R10 telemetry, events, and command-recording acceptance

Acceptance was run on 2026-08-19 with the Windows CUDA Release build on the
same RTX 4070 Laptop configuration used by the committed R9 evidence. Viewer
capture and performance modes were run separately so PNG readback did not
contaminate the profiled trials.

## Proven contracts

- Eleven GL-free `[r10]` cases passed with 64 assertions. They cover real-state
  aggregation, unique separation pairs, fixed-rate scheduling, allocation-free
  refresh, bounded/rate-limited aggregate events, transition and command
  terminal events, sidecar target snapshots, queue-based playback, malformed
  input rejection, and CLI/live-source constraints.
- The existing protocol-v1 decoder suite passed 109 assertions in ten cases;
  the existing replay suite passed 346 assertions in seven cases. Protocol-v1
  and replay files were not extended for command recording.
- A real CPU/OpenGL smoke recorded a selected-drone hold, drained the sidecar,
  and replayed it through the ordinary command queue to completion. The EVENTS
  capture is `r10-events-command-recording.png`.
- A real 2,000-drone CUDA/OpenGL smoke populated every TELEMETRY metric and
  separation warning. The capture is `r10-telemetry-cuda-2000.png`.
- UI source guards found no direct position/velocity writes and no access to
  `Simulation::mutable_state`.
- The complete developer matrix passed 168/168 tests and the CUDA Release
  matrix passed 173/173 tests.

## Performance

The gate ran ten 600-frame, 1600x900, 2x-MSAA, VSync-off trials with the GCS
opened directly to TELEMETRY. The monitor runs at 4 Hz; CUDA acquisition and
CPU aggregation have independent sparse profiler stages. The best telemetry
p99 across the ten trials was 0.4243 ms, below the 1 ms requirement.

The retained best-frame profile is `r10-telemetry-cuda-2000.csv`:

| Stage | CPU mean (ms) | CPU p99 (ms) | GPU mean (ms) | GPU p99 (ms) |
|---|---:|---:|---:|---:|
| frame | 0.5364 | 0.8966 | 0.0000 | 0.0000 |
| sim | 0.0279 | 0.1501 | 0.0000 | 0.0000 |
| telemetry readback | 0.0198 | 0.0863 | 0.0000 | 0.0000 |
| telemetry aggregation | 0.4260 | 0.4417 | 0.0000 | 0.0000 |
| pack | 0.1402 | 0.2843 | 0.0000 | 0.0000 |
| shadow | 0.0369 | 0.0711 | 0.0394 | 0.0420 |
| opaque | 0.0551 | 0.0859 | 0.4758 | 0.9175 |
| UI | 0.2406 | 0.5187 | 0.0173 | 0.0225 |
| present | 0.4476 | 1.1560 | 0.0000 | 0.0000 |

The committed R9 frame-p99 baseline is 0.9624 ms. R10 measured 0.8966 ms,
a 6.84% reduction and therefore below the 5% regression limit of 1.0105 ms.
No measured frame crossed the 16.667 ms desktop threshold.
