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
   **Closed on 2026-08-21 (P0): semantically separated without changing the
   legacy value.** See `docs/collision-model.md`.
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

## Phase 3 checkpoint

The native CPU path now includes signed-distance fields and outward normals for
spheres, vertical cylinders, and axis-aligned boxes; the source obstacle-field
normalization and spawn-footprint filtering; the radial, inbound-projection,
tangential, and 0.4 s lookahead terms; and the obstacle-top descent guard.

Grid, circle, V, column, arrow, helix, and rings formations are implemented with
collision-safe layered transitions. A dependency-free optimal assignment port
matches the Python/SciPy oracle, while all assignment and transition planning
stays outside the fixed-step loop. Crash handling detects live/live and obstacle
collisions, instantaneously disarms and stops new wrecks, pins wreck commands and
velocities, excludes existing wrecks from cascade detection, and prevents
`takeoff()` from reviving them.

The 20-second N=25 trajectory RMS errors on 2026-08-01 were:

- Grid: `1.05421e-06 m`; circle: `3.95361e-05 m`.
- V: `9.56498e-06 m`; column: `9.14814e-07 m`.
- Arrow: `2.60928e-06 m`; helix: `4.67505e-06 m`.
- Rings: `9.76535e-05 m`; grid-to-circle transition: `3.08488e-06 m`.
- Default-obstacle waypoint: `1.12928e-05 m`.

The crash-cascade trace matched discrete crashed state exactly. The complete
13-test suite passed with MinGW/GCC and MSVC 19.44.35219.0. The step-loop
allocation test remains green with the new obstacle/crash/transition work.

The `collision_radius = 0.3 m` conflict was left open at Phase 2. The native
implementation preserves the configured Python behavior, and its induced cascade
trace uses 0.1 m separation. The source tests that place drones 0.5 m apart while
describing a 1.0 m crash sphere were not ported literally.

**Closed on 2026-08-21 during P0 publication hygiene, semantically separated
without changing the legacy value.** `collision_radius` keeps its runtime value
of 0.3 m, so every committed fixture and every R0-R11 crash statistic stays
valid. `docs/collision-model.md` now distinguishes three concepts: the
less-sensitive 0.3 m legacy crash trigger compared centre-to-centre in
`src/sim/crash.cpp`; the conservative configuration-derived contact threshold
`2 * (arm_length + prop_diameter / 2) = 0.654 m`, which is an analysis quantity
and does not affect simulation state; and the 2.0 m operational separation
warning in `OperationsMonitor`. Two `[collision-model]` cases in
`tests/test_crash.cpp` pin both distances. No physical justification is
attributed to the retired 1.0 m value, because no source evidence for it exists.
From P2 onward the metrics export reports `legacy_crash_events` and
`conservative_contact_events` as separate counters.

## Phase 4 checkpoint

The three CuPy RawKernels are now compiled native CUDA: fused `swarm_step`,
`commit_and_integrate`, and production-formula `apf_repulsion`. CUDA is an
optional CMake language so CPU-only builds remain usable without a toolkit. The
Windows CUDA preset uses CUDA 12.9, targets SM 8.6 and 8.9, and keeps separable
compilation disabled.

`ISwarmBackend` now has concrete CPU and CUDA implementations plus automatic
factory dispatch. Selection preserves the Python N=500 crossover and normalized
`DRONE_BACKEND=cpu_par|gpu` override. CUDA allocations and host-to-device setup
happen in `reset()`. Control/integration steps launch into persistent device
buffers; state returns to the host only from `read_state()`.

On 2026-08-01, 50 all-pairs steps produced CPU/CUDA position RMS errors of
`1.99018e-07 m` at N=100 and `2.00499e-07 m` at N=1000. The CUDA-enabled suite
passed all 17 tests on CUDA 12.9.86, MSVC 19.44.35219.0, and an RTX 4070 Laptop
(SM 8.9). The CPU-only suite passed all 14 tests.

Native fused-kernel timings used 10 warmups, 100 CUDA-event samples, and reported
median/p99 milliseconds per compute+commit step:

| N | median | p99 |
|---:|---:|---:|
| 100 | 0.0174 | 0.0757 |
| 500 | 0.0727 | 0.0983 |
| 1,000 | 0.1525 | 0.1905 |
| 5,000 | 0.8376 | 1.4356 |
| 10,000 | 1.6445 | 2.2508 |

Command: `out\build\cuda-phase4\swarm-benchmark.exe`. The closest recorded
Python fused-kernel run (`results/raw_20260512_180047.csv`) measured about
`0.1904 ms` at N=1000 and `0.8719 ms` at N=5000, so the native medians are
slightly lower on this run.

Two performance decisions remain intentionally open. The CUDA backend currently
retains compact contiguous float3 storage to port the RawKernel contract exactly;
float3 versus padded float4 has not yet been benchmarked. The native crossover
also remains N=500 because the current native CPU backend is not yet the planned
OpenMP implementation; changing the threshold now would not be representative.

## Phase 5 checkpoint

Both backends now default to a uniform spatial grid with an explicit
`NeighborSearch::all_pairs` reference path. Cell size is
`max(avoidance_radius, collision_radius * 2)`. The CPU implementation computes
bucket membership and control outputs with OpenMP when available, then performs
a stable scatter into preallocated buckets. The CUDA implementation hashes
cells, counts with atomics, uses CUB `DeviceScan::ExclusiveSum`, and scatters
indices into persistent device storage. Each control tick scans only the 27
adjacent cells. Hash collisions are safe because distance checks remain exact;
duplicate neighbor-bucket hashes are suppressed. Dense neighborhoods fall back
to a linear all-pairs traversal because it is faster than indirect bucket
walks in that regime.

The native workload generator now reproduces NumPy `default_rng(42)` PCG64
output byte-for-byte for the benchmark's `U(-50, 50)` positions and
`U(-1, 1)` velocities. A unit test freezes the first generated values against
Python. Grid construction and compute are included inside every timed sample.
The CPU grid step and both CUDA paths allocate all storage in `reset()`; the CPU
path has a zero-allocation step assertion.

The high-level CPU `Simulation` also defaults to the grid for its production
APF and crash-pair scans. Its explicit all-pairs mode remains available for
parity. A dense 100-drone, 20-step comparison measured `2.30355e-07 m` position
RMS with identical armed/crashed state, and a separate induced-pair test checks
cascade masking exactly.

On 2026-08-02, this command on the RTX 4070 Laptop (SM 8.9), CUDA 12.9.86,
and MSVC 19.44 produced:

`out\build\windows-cuda\Release\swarm-benchmark.exe`

| N | backend | search | median ms | p99 ms |
|---:|:---|:---|---:|---:|
| 25 | CPU | grid | 0.0090 | 0.0188 |
| 1,000 | CPU | grid | 0.0998 | 0.2177 |
| 1,000 | GPU | grid | 0.1014 | 0.1925 |
| 1,250 | CPU | grid | 0.1421 | 0.3516 |
| 1,250 | GPU | grid | 0.1055 | 0.1781 |
| 10,000 | GPU | grid | 0.2579 | 0.3379 |
| 10,000 | GPU | all-pairs | 1.2216 | 1.4981 |

The 10,000-drone grid result is below the historical 5 ms target for this
simplified backend workload. The resulting legacy dispatch threshold is N=1250:
CPU grid was slightly faster at N=1000, while GPU grid was faster at N=1250.
`gpu_crossover_n` was updated from the inherited Python value of 500 to 1250
for this hardware. This is not an end-to-end simulation crossover: automatic
selection changes execution semantics while the CPU `Simulation` and CUDA
backend paths remain separate. The benchmark accepted `--all-pairs` to force
and report only the O(N²) reference path.

The CPU-only suite passes 19 tests and the CUDA-enabled suite passes 23 tests.
Grid/all-pairs parity is checked at N=100 and N=1000 with exact discrete
armed/crashed state. The recorded 20-step position RMS was `0.0 m` for both
CPU and CUDA at both acceptance sizes.

## Phase 6 checkpoint

The native executable now owns command-line parsing, fixed-step execution,
scenario sequencing, protocol-v1 serialization, WebSocket publication, and
JSONL recording. It accepts the required backend, all-pairs, headless, drone
count, wall-duration, and seed flags, plus scenario, recording, and WebSocket
controls. Scenario names and action order match the Python runner. Each step is
issued once, observes a settle period, waits on an altitude/target/transition
completion gate or timeout, then dwells before advancing.

The unified server uses port 8767 and sends `meta`, `obstacles`, and `state`
envelopes. A newly connected client receives metadata and the latest static and
dynamic snapshots. State publication is capped at 30 Hz; obstacles broadcast
only when their generation changes. Stable default IDs match Python's
`obs-1` through `obs-36`. The serializer reuses a reserved string buffer and
does not add a production JSON dependency. The bounded recorder never blocks
the simulation producer, counts saturated-queue drops, drains on shutdown, and
always receives metadata first.

IXWebSocket 12.0.1 is the one new production dependency. It was selected for
its small cross-platform server API, Windows socket initialization helpers, and
CPM-compatible CMake target. TLS, compression, demos, and installation rules
are disabled because the viewer uses local unencrypted `ws://` transport.

Acceptance results on 2026-08-02:

- The CPU-only suite passed all 30 tests; the CUDA suite passed all 34 tests.
- A Node WebSocket client received `meta → obstacles → state` from a native
  eight-drone run, and the JSONL recording began with protocol-v1 metadata.
- The unmodified production viewer build connected to a native N=10,000 CUDA
  run. Headless Chrome reported `CONNECTED`, drone count `10000`, one WebGL
  canvas, and 36 obstacles; the captured acceptance image is
  `out/phase6-viewer.png`.
- The first deterministic N=8 CPU/all-pairs frame was compared against a fresh
  Python CPU run with sensors disabled. Envelope and nested keys, IDs, strings,
  booleans, and discrete state matched exactly. Maximum absolute differences
  were `0` for position/orientation/battery/health/targets, `1.49e-08` for
  velocity, and `3.82e-07` overall (float32 obstacle representation).
- A direct N=10,000 CUDA WebSocket client received and parsed the first
  1,559,688-byte state envelope in 50 ms after connecting.

`scripts/viewer_live_smoke.mjs` provides the dependency-free DevTools check
used for render acceptance. It waits for the viewer's live button, connects it
to the already-running native server, verifies the connected/count DOM, and
captures a screenshot.

## Phase 7 checkpoint

The Python simulation engine is retired. The repository contains no Python
package or engine entry point, and `drone-sim` neither embeds nor launches a
Python interpreter. Python remains only in three offline development tools:
golden-trace export, recording comparison, and native benchmark plotting.

The golden-trace exporter is pinned to the final oracle revision
`86527bb8e6ab3185ac7fe30a4d0958eef569f313`. It rejects a checkout at another
commit and rejects tracked changes under `paralleldrone/`, while every fixture
manifest continues to record its source revision and dirty state. The native
benchmark can now write a stable CSV schema consumed by the retained
`benchmark/plot_results.py` post-processor.

The README now describes the finished native application rather than the port
sequence, and the CMake project version is 1.0.0. A Phase 7 CTest gate audits
the allowed Python files and oracle pin, while a separate smoke test launches
the built native runner on the CPU backend. This closes the port after the
complete CPU/CUDA suite and native smoke acceptance are green.

Final acceptance on 2026-08-02:

- `cmake --build --preset windows-cuda` completed with MSVC and CUDA 12.9;
  `ctest --preset windows-cuda --output-on-failure` passed 36/36 tests.
- `cmake --build --preset dev` completed for the CPU-only build;
  `ctest --preset dev --output-on-failure` passed 32/32 tests.
- The rebuilt benchmark wrote `out/phase7-benchmark.csv`; the plotting-only
  tool produced `out/phase7-benchmark.png`. The same run measured the N=10,000
  CUDA grid at 0.2508 ms median and 0.3430 ms p99.
- The exporter provenance check accepted the archived checkout at the pinned
  commit, and the native retirement smoke test exited successfully without a
  Python process in the simulation path.

## Phase R0 checkpoint

The first native-renderer phase now has a GLFW/OpenGL 4.5 window, protocol-v1
JSONL replay source with binary sidecar cache, z-up camera, one instanced cube
per drone, persistently mapped triple-buffered instance storage, asynchronous
GPU timer queries, an ImGui timing HUD, replay controls, CSV profiling, and PNG
readback. `drone-sim` remains GL-free and the browser WebSocket viewer remains
available alongside `drone-view`.

The Windows Release targets were configured and built on 2026-08-08 with MSVC
19.44.35219.0, CUDA 12.9.86, driver 610.74, and an RTX 4070 Laptop GPU. This
session inherited duplicate `PATH`/`Path` environment keys, so its non-persistent
child-process normalization preceded the ordinary preset commands:

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure
cmake --build --preset windows-cuda
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File scripts\r0_acceptance.ps1
```

When the fixture is absent, the script generates it with:

```powershell
out\build\windows-cuda\Release\drone-sim.exe `
  --backend gpu --headless --drones 10000 --duration 10 `
  --scenario none --no-websocket --record out\fixture-10000.jsonl.partial
```

The fixture was reused for the fresh acceptance run. The script first measured
renderer capacity with VSync disabled while preserving the deterministic
camera and screenshot:

```powershell
out\build\windows-cuda\Release\drone-view.exe `
  --replay out\fixture-10000.jsonl --loop --camera path:orbit `
  --vsync off --frames 2100 --profile out\r0-profile.csv `
  --screenshot out\r0.png
```

It then collected presentation-health evidence independently with:

```powershell
out\build\windows-cuda\Release\drone-view.exe `
  --replay out\fixture-10000.jsonl --loop --camera path:orbit `
  --vsync on --frames 2100 --profile out\r0-present-profile.csv
```

Fixture generation took 10.39 wall seconds. The JSONL is 32,872,964 bytes
(31.4 MiB), contains 21 full 10,000-drone state envelopes plus metadata and
obstacles, and produced a 3,785,232-byte sidecar. This is materially smaller
than the design draft's 400--500 MiB estimate: protocol-v1 text serialization
limited this wall-timed recording to 21 publications rather than the estimated
300. The 11.76-second state timeline still moves and loops, and the acceptance
screenshot visibly contains the 10,000 status-tinted cubes.

The VSync-off run completed in 2.79 wall seconds. Acceptance excludes frames
0--299 as warm-up and derives every statistic directly from the final 1,800
per-frame CSV groups; total CPU time remains the sum of each frame's `frame`
and `present` samples. It does not use the profiler summary's global dropped
count.

| Capacity metric (measured frames 300--2099) | Result |
|:---|---:|
| Total CPU frame mean | 0.784 ms |
| Total CPU frame p99 | 1.345 ms |
| Frames above 16.667 ms | 0 |
| Renderer-throughput acceptance | **PASS** |

The PNG is 3,109,813 bytes and visibly contains the real 10,000-drone frame at
the end of the deterministic `path:orbit` run. The separate VSync-on run took
15.71 wall seconds and evaluated all 2,100 presentation samples:

| Presentation-health metric | Result |
|:---|---:|
| Present CPU mean | 5.964 ms |
| Present CPU p99 | 12.001 ms |
| Present samples above 16.667 ms | 7 |

Those seven retained stalls occurred at frames 652, 856, 997, 1166, 1423,
1595, and 2022, with `glfwSwapBuffers` waits of 20.182, 24.783, 36.048,
31.907, 24.255, 21.480, and 40.426 ms respectively. They are presentation
health evidence and do not alter the renderer-capacity verdict. Interactive
runs continue to default to VSync on; `--vsync off` exists only to isolate
capacity measurement from the 144 Hz Windows/DWM presentation schedule. It
does not fix compositor scheduling.

For historical context, the earlier single VSync-on acceptance attempt had
two drops: frames 218 and 478 spent 17.633 ms and 17.239 ms in
`glfwSwapBuffers`, producing 18.275 ms and 17.786 ms total frames. Those
17--18 ms DWM waits were presentation jitter, not CPU/GPU renderer saturation.
No LOD, shadow, instance-layout, or simulation optimization was made for this
acceptance change. The fresh evidence is `out/r0-profile.csv`,
`out/r0-present-profile.csv`, and `out/r0.png`.

## Phase R1 checkpoint

R1 adds the real displaced terrain and punched-out skirt frame, an
equirectangular HDR background with SH9 diffuse irradiance, and instanced GLB
obstacles batched per `(subtype, variant, material)`. Missing terrain or sky
assets fall back to the debug scene, while missing or broken obstacle variants
are isolated and use their primitive collision hitboxes. The house auxiliary
material blocklist removes the known floating `Stairs` geometry.

Acceptance was run on 2026-08-08 from the CPU developer build. Catch2 exposes
the obstacle-transform marker as a tag rather than a discovered CTest name, so
the complete eight-case transform check was invoked directly:

```powershell
cmake --build --preset dev
out\build\dev\swarm_tests.exe "[obstacle-transform]"
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File scripts\r1_side_by_side.ps1
```

The transform suite passed 43 assertions across all eight cases. The comparison
script generated a fresh 50-drone/36-obstacle fixture, started a 120-second CPU
WebSocket run, served the retired Vite viewer on port 5173, enabled its realistic
mode through the existing dependency-free DevTools automation, and captured:

- `out/r1-native.png` from `drone-view --camera fixed:viewer-default --frames 60`
- `out/r1-browser.png` from the retired viewer's default camera

The visual comparison passed the R1 transform criteria for all five calibrated
variants:

| Variant | Ground contact | Relative scale / offset | Yaw |
|:---|:---:|:---:|:---:|
| tree 0 (`scale 1.08`, sink 4.0 m) | Match | Match | Match |
| tree 1 (`scale 1.95`, sink 5.9 m) | Match | Match | Match |
| tree 2 (`scale 1.52`, sink 6.95 m) | Match | Match | Match |
| house 0 (`scale 0.96`) | Match | Match | Match |
| house 1 (`scale 1.78`, tuned offset) | Match | Match | Match |

No manifest calibration was changed. The browser capture includes embedded GLB
material textures that the R1 native material path does not yet upload, so
surface appearance differs even though geometry and transforms match. The
native terrain also has a darker tone response. Those differences are recorded
as appearance limitations; they do not change the explicit R1 acceptance axes
of ground contact, relative scale, and yaw. Both renderers show the five model
variants at their corresponding stable obstacle positions, and neither native
house variant contains the filtered floating-stairs artefact.

## Phase R2 checkpoint

R2 replaces the replay cubes with the active drone manifest's real GLB. The
body material buckets are baked into one vertex stream per LOD, preserving one
instanced body draw per LOD while retaining base color, metallic and roughness
factors. The four rotor nodes are combined into one instanced mesh; the vertex
shader applies the viewer-parity 60 RPM rotation with alternating directions.
Realistic mode leaves those material factors untinted, while debug mode applies
the existing armed/crashed status colors. Both material mode and shadows can be
changed live in the Render Settings panel.

The authored L0 contains about 241,000 triangles. It remains intact and is
limited to the nearest 500 visible drones. Since the retired viewer shipped no
separate low-poly model, L1 is a merged per-material box proxy (no rotors), and
L2 is a camera-facing point sprite. `DronePacker` extracts the camera frustum,
classifies all three LODs, demotes overflow L0 candidates to L1, and writes
compacted persistent-buffer lists without per-frame allocation. Replay packing
is CPU-side in R2; R3 replaces that producer with CUDA-GL interop without
changing the classification contract.

Shadows use one 1024-square orthographic near cascade at the documented sun
position. The depth pass always uses L1 geometry and excludes rotors. Drone
materials and displaced terrain receive the map. The pass is independently
timed and can be disabled with `--shadows off` or the live checkbox.

Acceptance was run on 2026-08-08 from the MSVC/CUDA Release build:

```powershell
cmake --build --preset windows-cuda
out\build\windows-cuda\Release\swarm_tests.exe "[r2]"
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File scripts\r2_acceptance.ps1
```

The GL-free R2 suite passed six cases, including allocation-free replay packing,
nearest-count L0 capping, frustum/LOD compaction, real GLB body/rotor merging,
and CLI shadow selection. The complete developer and CUDA matrices passed 107
and 111 tests respectively.

The acceptance gate rendered 2,100 frames at 2560x1440 with VSync off, discarded
300 warm-up frames, and measured the final 1,800 against every renderer budget:

| Budget | Mean (ms) | p99 (ms) | Limit (ms) |
|:---|---:|---:|---:|
| Instance pack CPU | 0.098 | 0.174 | 0.500 |
| Shadow GPU | 0.136 | 0.690 | 2.000 |
| Opaque GPU | 1.032 | 1.710 | 5.000 |
| UI GPU | 0.006 | 0.009 | 1.000 |
| Render-thread CPU | 0.836 | 1.582 | 2.000 |
| Total GPU | 1.174 | 1.845 | 8.000 |
| Total frame CPU + present | 1.211 | 1.933 | 16.667 |

All budgets passed with zero measured dropped frames. Evidence is
`out/r2-profile.csv` and `out/r2.png`.

## Phase R3 checkpoint

R3 adds `drone-view --live`, which owns the selected native backend and advances
it at the engine's fixed 0.004-second cadence in the renderer process. CPU live
state reuses the R2 persistent-mapped packing path. The CUDA backend instead
exposes borrowed device position/velocity pointers through a CUDA-free public
contract. Its pack kernel maps the three OpenGL LOD VBOs, performs frustum/LOD
classification and compaction directly from device state, and writes indirect
draw commands into a fourth registered GL buffer. OpenGL consumes those
commands without reading compacted counts or instance data back to the host.

The ImGui surface now includes a clipped/searchable 10,000-entry drone list,
selected-drone position, velocity, yaw, battery/health and status, plus camera
follow. CUDA telemetry reads back only the selected drone's position and
velocity. No selection is active in acceptance, keeping the production render
path free of device-to-host copies.

Acceptance was run on 2026-08-08 from the MSVC/CUDA Release build:

```powershell
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File scripts\r3_acceptance.ps1
```

The complete developer and CUDA suites passed 110 and 115 tests respectively.
The live acceptance rendered
2,100 frames at 2560x1440 with VSync off, discarded 300 warm-up frames, and
measured the final 1,800:

| Budget | Mean (ms) | p99 (ms) | Limit (ms) |
|:---|---:|---:|---:|
| Simulation CPU | 0.048 | 0.260 | 4.000 |
| CUDA–GL pack CPU | 0.141 | 0.342 | 0.500 |
| Render-thread CPU | 0.927 | 1.569 | 2.000 |
| Total GPU | 1.102 | 1.542 | 8.000 |
| Total frame CPU + present | 1.625 | 2.397 | 16.667 |

All budgets passed with zero dropped frames. A separate 120-frame Nsight
Systems CUDA/OpenGL trace reported CUDA memset, host-to-device initialization,
and device-to-device spatial-grid operations, with **no device-to-host memcpy**.
Evidence is `out/r3-profile.csv`, `out/r3.png`, and `out/r3-nsys.nsys-rep`.

## Phase R4 checkpoint

R4 makes `assets/environments/*/pack.json` authoritative for terrain, sky,
lighting, spawn, calibrated obstacle models, and stable obstacle placements.
The migrated `default` pack preserves all 36 normalized production obstacles;
`meadow` and `dusk` share its immutable LFS assets while supplying distinct
layouts and presentation settings. Absolute/traversing paths and incomplete
packs fail before they can replace the active scene.

The native Environment combo uses a worker-backed loader. A completed pack is
committed only at the beginning of a render frame; shared GPU resources stay in
place, obstacle batches and uniforms update, the shadow sun moves, and the live
source receives one normalized obstacle replacement/generation. The old scene
remains valid through every load error. `drone-sim` now seeds both CPU flight
and WebSocket obstacle publication from the default pack rather than its
compiled legacy field.

The separate browser viewer was synchronized with `scripts/r4_sync_browser.ps1`.
Its production build serves this repository's asset directory and its terrain,
obstacle, and HDR paths resolve through environment packs, so there is no copied
world manifest or binary.

Acceptance on 2026-08-08 used the CUDA Release build and switched a live 10,000
drone run from `default` to `dusk`. The worker request at frame 240 committed at
frame 241. The frame-boundary commit cost 0.064 ms; the complete frame including
presentation cost 1.252 ms against the 16.667 ms gate, and obstacle generation
advanced to 2. The developer and CUDA matrices passed 115 and 120 tests. The
browser viewer passed its production TypeScript/Vite build and all 137 tests.

## Phase R9 checkpoint

R9 replaces the GCS MISSION history stub with a top-down tactical workspace.
The map uses world x/y directly, renders all drone markers in one OpenGL point
draw, overlays simulation bounds, obstacle footprints, group/selection colour,
and planned waypoint paths, and uses an R32UI pass for click selection. CPU and
replay sources stream borrowed `FrameView` positions into pre-sized storage.
CUDA writes x/y into an optional fifth resource during the existing CUDA–GL
instance pack, so the map requires no full-state host readback. Position data
refreshes at 8 Hz while map pan, zoom, picking, and planner controls remain
frame-rate responsive.

The GL-free mission model supports bounded add/edit/remove/reorder operations.
Execution atomically submits each waypoint as an existing R8 set-speed command
followed by a completion-gated move command. Target indices are snapshotted at
issue time, queue capacity is checked before mutation, and the existing serial
command lifecycle prevents a later waypoint from starting before the current
gate completes. UI code never writes position or velocity.

Acceptance on 2026-08-19 passed ten `[r9]` cases and 123 assertions, captured a
real 2,000-drone CUDA tactical map, and selected a best-of-ten 600-frame profile
at 1600x900, 2x MSAA, VSync off. Frame p99 was 0.9624 ms versus the committed
R8 baseline of 0.8795 ms: a 9.43% increase below the 10% limit. Detailed stage
timings and artifacts are in `docs/evidence/r9-acceptance.md`.

## Phase R10 checkpoint

R10 replaces the TELEMETRY and EVENTS stubs with operational views backed by a
fixed-capacity monitor. At 4 Hz it aggregates active/total count, average
altitude and speed, centre/radius, formation error, and separation state.
`SpatialGridCpu` supplies unique nearby pairs from preallocated buckets and
visit stamps; an adaptive 2 m/8 m search avoids an all-pairs scan while marking
minimum separation as a lower bound when no exact nearby pair exists. CUDA
position and velocity acquisition is pipelined through pinned buffers and an
event, leaving device readback and CPU aggregation as separate profiler stages.

The bounded 256-entry event log records real crash, transition, command gate,
failure/timeout, and aggregated separation events. Separation warnings are
rate-limited, large crash batches are summarized, and drone subjects can be
selected or focused from the clipped event list. The monitor update is
allocation-free after construction.

Accepted CPU-live commands can also be recorded to a versioned JSONL sidecar.
Selection and group targets are normalized to immutable sorted index snapshots,
and playback submits due entries through the existing R8 command centre and its
normal lifecycle gates. Protocol-v1 recording and replay were deliberately left
unchanged; malformed, non-monotonic, non-finite, or out-of-range sidecars fail
before playback begins.

Acceptance on 2026-08-19 uses the Windows CUDA Release build, the committed R9
2,000-drone profile, and the exact commands in `scripts/r10_acceptance.ps1`.
Detailed contract results, stage timings, and captures are recorded in
`docs/evidence/r10-acceptance.md`.

## Phase R11 checkpoint

R11 completes the environment-art pass without changing the calibrated world.
The terrain fragment path now layers grass, earth, and rock from existing
height and normal data, adds large-scale colour and roughness variation, and
uses distance fog to meet a more natural horizon. Building batches retain the
same models, instance transforms, dimensions, and collision primitives while
their glTF materials gain stable per-instance tint, window treatment, roof
detail, specular response, and near-ground contact darkening. The sky and
drone paths share the same ambient and aerial-perspective controls. CPU terrain
height sampling and every simulation collision path remain untouched.

One `QualityPreset` now folds the R7 and R11 settings together. Low is exactly
R7's 2x MSAA, 3x3 PCF, 8x anisotropy, and legacy shader treatment; Medium,
High, and Ultra progressively raise filtering, atmosphere, art detail, and
anti-aliasing, with Ultra alone selecting the 5x5 shadow kernel. The Render
Settings panel exposes only this preset, while `--quality
low|medium|high|ultra` makes it deterministic for captures. An explicit
`--msaa` remains a compatibility override for scripted work.

Acceptance on 2026-08-19 used the Windows CUDA Release build. The deterministic
Low capture was byte-identical to the legacy R7 debug contract, geometry and
collision suites stayed green, and real Low/High 2,000-drone captures verified
the visual split. The best of ten 600-frame High trials measured 1.0175 ms
frame p99 versus the R10 baseline of 0.8966 ms, a 13.48% increase inside the
15% limit. The developer and CUDA matrices passed 171/171 and 176/176 tests.
Exact artifacts and commands are in `docs/evidence/r11-acceptance.md` and
`scripts/r11_acceptance.ps1`.

## Publication P1 measurement-integrity checkpoint

P1 replaces the single historical benchmark interface with two explicit modes.
`backend` measures the comparable simplified CPU/CUDA `ISwarmBackend` workload:
one neighbor build, `compute_control(0.02)`, and `integrate(0.02)`. It advances
0.02 simulated seconds and is not `Simulation::step()`. `end-to-end` measures
the authoritative CPU application path by calling `Simulation::step()`, which
runs one 0.02 s control tick and five 0.004 s `PhysicsEngine` substeps. CUDA
end-to-end remains `not_available` until publication phase P3 establishes
semantic parity; the benchmark never substitutes the simplified CUDA workload.

The benchmark now builds without CUDA, validates its full CLI, reconstructs the
complete workload for each in-process repeat, records each repeat and an
aggregate in CSV schema `p1-v1`, and writes hardware/toolchain/repository
metadata in `p1-metadata-v1`. RTF is total simulated seconds divided by total
measured wall seconds. Percentiles use R-7 linear interpolation and dispersion
uses sample standard deviation. The plotting tool accepts both the new schema
and the historical five-column format while labelling measurement modes
separately.

The N=1250 automatic-selection constant was not re-estimated. It remains a
legacy simplified-backend dispatch threshold and changes execution semantics;
it is not evidence of end-to-end CPU/CUDA parity. Exact P1 commands, smoke data,
limitations, and the open R11 scheduling-jitter result are recorded in
`docs/evidence/p1-measurement-integrity.md`.

## Paper phase P2 checkpoint

P2 turns `drone-sim` into a deterministic experiment producer without changing
the seed-42 CPU trajectory contract. Runs terminate by integer simulated ticks
(0.02 s CPU, 0.004 s pre-parity CUDA), not wall time. Seeded initialization is
repeatable, with seed 42 retaining the legacy layout exactly.

`MetricsRecorder` samples the existing telemetry and state into a fixed-capacity
queue; its producer performs no allocation or file I/O after warm-up. The
background writer emits `p2-v1`, drains before the `p2-metadata-v1` manifest is
finalized, and converts a drop or writer error into a failed run. Derived fields
include path length, unique crash/contact transitions, completion time, and the
five-second deadlock latch.

The PowerShell matrix runner isolates every cell in its own process and retains
raw CSV, manifest, stdout, and stderr. The standard-library Python aggregator
writes a separate long-form result with count, sample standard deviation, and
95% confidence interval; it never mutates raw inputs. Acceptance on 2026-08-26
passed the 194-test dev and MSVC matrices and the 199-test CUDA matrix. The
retained six-cell CPU smoke has 41 rows per 10-second run, exact final times,
and zero drops. See `docs/evidence/p2-experiment-infrastructure.md`.
