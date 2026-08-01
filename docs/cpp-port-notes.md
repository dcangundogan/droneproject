# Native C++ port notes

## Phase 0 source audit

The Python implementation is the behavioral oracle. The audited components are:

- `gpu/simulation.py`: owns configuration, float32 state, 50 Hz controller,
  physics integration, APF/SDF avoidance, formations, transitions, crashes,
  state publication, and scenario completion gates.
- `gpu/cuda_kernels.py`: contains the fused Boids step, commit/integrate, and
  production APF all-pairs kernels. All accept contiguous float32 `(N, 3)` data.
- `backend.py`: selects CPU below the measured `N=500` crossover, selects GPU
  at or above it when available, and honors `DRONE_BACKEND=cpu_par|gpu`.
- `networking/unified_websocket_server.py`: defines protocol version 1 and the
  `meta`, `state`, and `obstacles` envelopes on port 8767 with a 30 Hz state cap.
- `gpu/sensors.py`: simulates rate-gated IMU/GPS/barometer/magnetometer data and
  performs complementary attitude and Kalman position/velocity filtering.
- `simulation/lightweight_physics.py`: provides the secondary motor mixer,
  first-order motor lag, BET thrust, drag/wind, Euler integration, and ground path.
- `benchmark/`: uses seeded float32 workloads, warmups, repeats, CPU wall-clock
  timing, and synchronized CUDA-event timing. Existing results use mean/std; the
  native benchmark must additionally report median/p99 as required by the port.
- `tests/`: freezes crash-stop/cascade behavior and the WebSocket/JSONL protocol.

## Parity-sensitive conflicts

1. The current Python `GPU` path performs one physics step at `0.02 s`, while
   CPU performs five steps at `0.004 s`. The native prompt separately declares
   five `0.004 s` substeps non-negotiable for every backend. This must be resolved
   before GPU trajectory parity can have one unambiguous oracle.
2. `SimulationConfig.collision_radius` is `0.3 m`, but crash tests and comments
   describe a `1.0 m` crash sphere and place pairs `0.5 m` apart. On 2026-08-01,
   the unmodified source `tests/simulation` suite produced `4 failed, 14 passed`;
   all four failures are consequences of this mismatch. The intended constant
   must be confirmed before Phase 3.
3. `LightweightPhysicsEngine.compute_blade_element_thrust` has previously been
   reported as incorrectly indented in `benchmark/NOTES.md`. Preserve source
   behavior until an explicit decision is made.
4. The WebSocket obstacle generation watermark is shared across all clients.
   The source documents that a second connection can starve an existing client
   of an obstacle update. Protocol parity initially preserves this behavior.

No Python behavior was changed in Phase 0.

## Phase 2 checkpoint

The native CPU all-pairs controller preserves the Python loop ordering and
float32 operations for attraction, kinematic braking, the `0.15 m` deadband,
approach-boosted drone repulsion, perpendicular damping, and velocity caps.
The fixed-step loop computes control once at 50 Hz and performs five physics
substeps at `0.004 s`. Its steady-state `step()` path performs zero heap
allocations after warmup.

The 20-second, 25-drone golden-trace results on 2026-08-01 were:

- Takeoff and hover position RMS error: `7.8231e-07 m`.
- Waypoint flight position RMS error: `2.08136e-06 m`.
- Target values and discrete armed/crashed state matched exactly.

Both trajectories are below the required `0.05 m` RMS limit. The five-test
suite passed with both GCC 15.2.0 (MinGW) and MSVC 19.44.35222. The validation
commands were `cmake --build --preset dev && ctest --preset dev` and
`cmake --build --preset windows-msvc && ctest --preset windows-msvc` from the
matching compiler environments.
