# R9 tactical-map and mission acceptance

Acceptance was run on 2026-08-19 with the Windows CUDA Release build on the
same RTX 4070 Laptop configuration used by the committed R8 evidence.

## Proven contracts

- Ten GL-free `[r9]` cases passed with 123 assertions. They cover bounded
  waypoint CRUD and validation, stable reordering, atomic sequence submission,
  immutable selection/group target snapshots, multi-waypoint gate ordering,
  no command-path teleportation, map coordinate round trips, cursor-anchored
  zoom, captured map input, and allocation-free packing of 2,000 positions.
- The mission compiler emits the existing R8 `set_speed` and gated `move_to`
  commands. A two-waypoint group mission completed all four command records in
  order while leaving untargeted drone targets unchanged.
- UI source guards found no direct position/velocity writes and no access to
  `Simulation::mutable_state`.
- The real OpenGL smoke rendered 2,000 CUDA drones, obstacles, shared
  selection, world bounds, and the mission workspace to
  `r9-tactical-map-cuda-2000.png`.
- CUDA positions remain device-resident. The tactical buffer is an optional
  fifth resource in the existing CUDA–OpenGL pack operation and is updated at
  8 Hz; no full swarm readback or synchronized host position copy is kept.

## Performance

The gate ran ten 600-frame, 1600x900, 2x-MSAA, VSync-off trials with the GCS
opened directly to MISSION. The best profile is
`r9-map-cuda-2000.csv`:

| Stage | CPU mean (ms) | CPU p99 (ms) | GPU mean (ms) | GPU p99 (ms) |
|---|---:|---:|---:|---:|
| frame | 0.5590 | 0.9624 | 0.0000 | 0.0000 |
| sim | 0.0293 | 0.2196 | 0.0000 | 0.0000 |
| pack | 0.1431 | 0.2799 | 0.0000 | 0.0000 |
| shadow | 0.0340 | 0.0558 | 0.0393 | 0.0410 |
| opaque | 0.0505 | 0.0787 | 0.4578 | 0.8325 |
| UI | 0.2686 | 0.5930 | 0.0233 | 0.0338 |
| present | 0.3585 | 0.9010 | 0.0000 | 0.0000 |

The committed R8 frame-p99 baseline is 0.8795 ms. R9 measured 0.9624 ms,
a 9.43% increase, below the 10% limit of 0.9675 ms. No measured frame crossed
the 16.667 ms desktop threshold, and the renderer frame tail remained below
1 ms.
