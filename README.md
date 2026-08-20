# Paralleldrone Native

Paralleldrone Native is the completed C++20 port of the drone-swarm simulator.
The fixed-step engine, CPU and CUDA backends, spatial neighbor search, scenario
runner, WebSocket publisher, and JSONL recorder are native. Python is not loaded
or launched by `drone-sim`.

The simulation uses float32 Structure-of-Arrays state, a 50 Hz controller, and
five 0.004-second physics substeps per control tick. The production neighbor
search is a uniform spatial grid; `--all-pairs` retains the deterministic O(N²)
reference path. Backend auto-selection uses the measured native crossover of
1,250 drones on an RTX 4070 Laptop.

The native renderer is complete through R11. `drone-view` provides replay and
in-process live-engine sources, real drone and world assets, three compacted
LODs, mipmapped anisotropic terrain, PCF shadows, runtime MSAA,
CUDA–OpenGL zero-copy instance and selection-marker packing, z-up camera modes,
shared selection/follow panels, interactive orbit/pan/zoom controls, profiling,
scripted PNG readback, a DPI-aware ImGui HUD,
asynchronously swappable environment packs, and a live environment editor. The
editor supports GPU picking, ImGuizmo transforms, obstacle placement/deletion,
independent visual and collision-shape editing, terrain parameters, save/save-as,
and a 50-operation undo/redo history. Edits use the simulation's normal obstacle
update path, so drones react immediately. Press `G` to open the Ground Control
Station: it provides all/group/selection/single-drone targeting, group CRUD,
bounded command history, live pause/speed, and real queued commands for takeoff,
land, hold, move, altitude, speed, return-home, and formations. State-changing
GCS commands are intentionally CPU-live-only; CUDA live mode keeps GCS
inspection, selection, groups, timing controls, and history available while
disabling command buttons explicitly. The R9 mission workspace adds a batched
top-down tactical map with pan, zoom, GPU picking, group/selection colours,
obstacles, planned paths, and bounded editable waypoint missions. CUDA map
positions remain device-resident and refresh at an operator-facing 8 Hz while
map interaction stays frame-rate responsive. R10 adds allocation-free 4 Hz
swarm telemetry, a bounded operational event stream, and protocol-safe JSONL
command sidecars that replay through the normal gated command queue. R11 adds
layered terrain materials, varied building surfaces and windows, improved
ground contact, and distance atmosphere. A single Low/Medium/High/Ultra preset
controls R7 anti-aliasing, filtering, shadow kernels, and the R11 art treatment;
Low is the exact R7 rendering contract. Use `--quality high` for scripted
high-quality captures. The browser viewer reads the same pack tree and can run
alongside the native window.

Simulation port phases 0–7 and native-renderer phases R0–R11 are complete.

## Requirements

- CMake 3.25 or newer
- A C++20 compiler (Visual Studio 2022 on Windows or GCC on Linux)
- Ninja for the `dev`, `linux-gcc`, and `sanitizers` presets
- Git LFS for the R1 world assets
- CUDA Toolkit 12.x for the optional CUDA build
- An OpenGL 4.5-capable driver for `drone-view`

Dependencies are pinned and fetched through CPM. IXWebSocket is the production
transport; the native renderer uses GLFW, glad, Dear ImGui, ImGuizmo, GLM,
cgltf, and stb_image. Catch2 is test-only. Picojson is private to the renderer's
cold-path asset manifest and command-sidecar parsers; the hot protocol decoder
remains hand-rolled.
CUDA builds target SM 8.6 and 8.9 by default.

OpenGL was chosen over Vulkan because the swarm renderer is a small number of
instanced draws; Vulkan's additional setup and synchronization surface would
not buy useful throughput for this workload. There is intentionally no second
native graphics backend.

## Build and test

Fetch the Git LFS payloads after cloning so the terrain, sky, drone, and
obstacle assets under `assets/` are available to the native renderer:

```powershell
git lfs install
git lfs pull
```

CPU developer build:

```powershell
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

Windows release build with CUDA:

```powershell
cmake --fresh --preset windows-cuda
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

Additional presets are available for MSVC release, Linux/GCC release, and
ASan+UBSan. CUDA is optional; CPU-only builds contain no CUDA runtime dependency.

## Run

Run 25 drones on CPU for ten seconds:

```powershell
.\out\build\windows-cuda\Release\drone-sim.exe `
  --backend cpu --headless --drones 25 --duration 10
```

Stream 10,000 drones from CUDA to the protocol-v1 browser viewer:

```powershell
.\out\build\windows-cuda\Release\drone-sim.exe `
  --backend gpu --headless --drones 10000 --duration 30 --websocket
```

The native server listens on `ws://localhost:8767`. The unchanged viewer from
the retired application can use **Connect Live**. Record the published stream
with `--record .\out\state.jsonl`; the first line is always a `meta` envelope.

Scripted CPU runs support `demo`, `patrol`, `survey`, `orbit`, `showcase`, and
`arrow_dance` in addition to `none`:

```powershell
.\out\build\windows-cuda\Release\drone-sim.exe `
  --backend cpu --headless --scenario showcase --scenario-no-loop `
  --duration 60 --websocket --record .\out\showcase.jsonl
```

Use `--backend auto` for native crossover-based dispatch, `--all-pairs` for the
reference neighbor search, and `--help` for the complete runner interface.
`DRONE_BACKEND=cpu_par` or `DRONE_BACKEND=gpu` overrides automatic dispatch.

### Native renderer

Render a protocol-v1 JSONL recording in the additional native window:

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --replay .\out\state.jsonl --loop --camera path:orbit `
  --frames 1800 --profile .\out\profile.csv `
  --screenshot .\out\frame.png
```

Run the native CUDA engine and renderer together, with no WebSocket or replay
serialization between them:

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend gpu --drones 10000 --camera orbit
```

`--backend auto|cpu|gpu` and `--drones N` configure live mode. The Drones and
Drone Detail panels provide allocation-free clipped numeric search, shared
selection, telemetry, focus, and camera follow. Battery and health use the
simulation's 0–100 percentage convention and are marked unavailable in replay.
Selecting a CUDA drone enables a small explicit telemetry
readback; the normal unselected render path remains device-resident.

In interactive `orbit` mode, left-drag orbits, middle-drag or Shift+left-drag
pans, and the wheel zooms proportionally. `F` focuses the selected drone and
`R` resets the orbit pose. `F1` toggles controls, `F3` toggles performance, and
Escape collapses the drone list. Arrow and PageUp/PageDown keys navigate the
list. ImGui panels and the environment gizmo always take input priority.

`--camera` accepts interactive `orbit`, deterministic `path:orbit`, and
`fixed:viewer-default`. `--frames 0` runs until the window closes; a positive
value enables scripted exit. `--width` and `--height` set the initial window,
while `--profile` and `--screenshot` write the measured CSV and final PNG.
`--loop` repeats the recording. Interactive runs default to `--vsync on`;
`--vsync off` is available for renderer-capacity profiling. Disabling VSync
isolates renderer throughput from the desktop compositor's presentation
schedule; it does not fix or suppress compositor jitter. `--realistic` and
`--debug` select the initial visual mode. R2 realistic mode renders the drone
manifest's material factors without status tint, while debug mode applies the
armed/crashed colors. `--shadows on|off` controls the 1024-square near-cascade
shadow map; both settings are also live in the Render Settings panel.

Live CPU sessions can record accepted GCS commands to a separate JSONL sidecar
and replay them later without changing protocol-v1 recordings:

```powershell
.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend cpu --drones 100 `
  --command-record .\out\commands.jsonl
.\out\build\windows-cuda\Release\drone-view.exe `
  --live --backend cpu --drones 100 `
  --command-replay .\out\commands.jsonl
```

The GCS TELEMETRY section reports active/total drones, altitude, speed, centre,
radius, minimum separation, formation error, and separation warnings at 4 Hz.
EVENTS exposes the bounded crash, transition, gate, failure/timeout, and
separation stream; drone events can select or focus their subject.

Environment packs live under `assets/environments/<id>/pack.json`. Select one at
startup with `--environment default|meadow|dusk`, or use the Environment combo
in Render Settings. A selection is parsed and validated on a worker while the
old scene keeps rendering, then committed at a frame boundary. For automated
checks, `--switch-environment ID --switch-frame N` requests and reports a
scripted mid-flight swap. `drone-sim` and its WebSocket clients use the default
pack's obstacle placements and spawn altitude as the same source of truth.

The Environment Editor panel is available during replay and live runs. Choose
an obstacle subtype, variant, and collision shape, select **Place on terrain**,
then click in the scene. Click an existing obstacle to select it through the GPU
ID buffer. Use `W`, `E`, and `R` for translate, rotate, and scale; hold Shift
while translating to snap to 10 m increments. Visual scale/yaw and sphere,
cylinder, or box hitboxes can be edited independently. The panel also exposes
terrain size, maximum height, mesh segments, hitbox overlays, delete, undo/redo,
save, and save-as. Saving writes the active `pack.json`; save-as creates a sibling
pack while preserving valid references to shared immutable assets.

The browser viewer remains in its separate repository. Point its loaders at
this pack tree without copying assets by running:

```powershell
.\scripts\r4_sync_browser.ps1 -ViewerDir C:\path\to\viewer
```

Run the fixed R0 performance check with Windows PowerShell 5.1 or newer:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r0_acceptance.ps1
```

The script measures renderer throughput and desktop presentation health in
separate runs. On 2026-08-08, the VSync-off run rendered 2,100 fixed-path
frames, discarded 300 warm-up frames, and passed the unchanged 16.667 ms
capacity target over the final 1,800: 0.784 ms mean, 1.345 ms p99, and zero
measured drops. The VSync-on evidence run measured 5.964 ms mean and 12.001 ms
p99 presentation time and retained seven presentation samples above 16.667 ms.
The earlier two drops were 17--18 ms `glfwSwapBuffers`/Windows DWM waits, not
CPU or GPU renderer saturation. See `docs/cpp-port-notes.md` for the exact
commands, artifacts, and limitations.

Run the R2 real-drone budget gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r2_acceptance.ps1
```

This renders the deterministic 10,000-drone fixture at 2560x1440 with the full
GLB L0, merged low-poly L1, point-sprite L2, shader-driven rotors, frustum
culling, status/material modes, and near-cascade shadows. On 2026-08-08 the
1,800 measured frames (after 300 warm-up frames) passed every R2 budget: pack
CPU 0.098/0.174 ms mean/p99, shadow GPU 0.136/0.690 ms, opaque GPU
1.032/1.710 ms, UI GPU 0.006/0.009 ms, render CPU 0.836/1.582 ms, and total GPU
1.174/1.845 ms, with zero dropped frames.

Run the R3 live-engine and zero-copy gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r3_acceptance.ps1
```

The gate runs 10,000 CUDA drones in-process, renders 2,100 frames at 1440p,
checks simulation/pack/render budgets over the final 1,800, and captures a
short Nsight Systems trace. On 2026-08-08 it passed with sim CPU 0.048/0.260 ms,
pack CPU 0.141/0.342 ms, total GPU 1.102/1.542 ms, total frame 1.625/2.397 ms,
zero drops, and no CUDA device-to-host copies in the unselected render path.

Run the R4 mid-flight hot-swap gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r4_acceptance.ps1
```

The gate switches a live 10,000-drone CUDA run from `default` to `dusk` and
requires the frame-boundary commit and complete swap frame to remain below
16.667 ms while obstacle generation advances. The 2026-08-08 acceptance run
committed on the frame after the request, with a 0.064 ms commit and a 1.252 ms
complete frame.

Run the final R5 environment-editor gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r5_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R5 verifies the 50-operation history, immediate live-simulation deflection after
placing an obstacle, and identical reload after save-as. It also starts a real
OpenGL viewer to exercise the ImGuizmo and R32UI GPU-picking paths. Pass
`-SkipViewer` only when running the GL-free contract tests without a display.

Run the R6 interactive-camera and HUD-shell gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r6_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R6 verifies shared selection, camera input priority and deterministic scripted
modes, responsive DPI-aware layouts, framebuffer-scaled picking coordinates,
real OpenGL startup at the target resolutions, and the 2,000-drone frame-p99
limit against the captured pre-R6 profile.

Run the R7 rendering-quality gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r7_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R7 verifies off/2x/4x/8x MSAA and front-buffer PNG readback, terrain mip and
anisotropic-filtering policy, 3x3 PCF shadows, stable far-drone billboards, and
the independent CPU/CUDA instanced selection ring. Interactive mode defaults to
2x MSAA; scripted runs default off so R0–R6 evidence remains comparable. The
gate records five interleaved 600-frame trials per AA level under
`out/r7-acceptance`, preserves each level's best profile in `docs/evidence`,
reports the no-AA control, and applies the 10% R6 frame-p99 limit.

Run the R8 command-layer and Ground Control Station gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r8_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R8 verifies command lifecycle and target snapshots, group management and shared
selection, subset-safe simulation controls, live pause/speed, responsive GCS
layout, and a source guard against direct UI writes to drone position or
velocity. It also runs a real CPU command through the queue to completion,
captures the 2,000-drone CUDA inspection UI, and compares five 600-frame GCS
trials at 2x MSAA with the committed R7 frame-p99 baseline.

Run the R9 tactical-map and mission-planner gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r9_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R9 verifies bounded waypoint editing, atomic command-sequence submission,
group mission gating without teleportation, allocation-free map transforms,
map input priority, a real CUDA/OpenGL tactical-map capture, and the 2,000-drone
frame-p99 limit against the committed R8 baseline. Use `--gcs-section mission`
to open the tactical workspace directly in scripted runs.

Run the R10 telemetry, events, and command-recording gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r10_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R10 verifies allocation-free fixed-rate aggregation through `SpatialGridCpu`,
bounded and rate-limited real events, command-sidecar record/replay through the
ordinary R8 queue, unchanged protocol-v1/replay behavior, real CPU and CUDA
OpenGL captures, telemetry below 1 ms per sampled update, and the 2,000-drone
frame-p99 limit against the committed R9 baseline.

Run the R11 environment-art and unified-quality gate with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r11_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release
```

R11 verifies that Low is byte-identical to the legacy R7 render contract,
terrain height sampling and obstacle transforms/collisions are unchanged, and
High adds terrain, material, contact, and aerial-perspective treatment. It
captures Low and High at 2,000 drones and compares the best of ten 600-frame
High trials with the committed R10 frame-p99 baseline, allowing at most 15%.

## Benchmark and plot

The CUDA preset builds the native benchmark. It reports median and p99 control
tick times and can write plotting input directly:

```powershell
.\out\build\windows-cuda\Release\swarm-benchmark.exe `
  --csv .\out\benchmark.csv
python .\benchmark\plot_results.py .\out\benchmark.csv `
  --output .\out\benchmark.png
```

Python is used only for this optional offline plot. It is not part of benchmark
execution or the simulator. The Phase 5 measurements and their exact command
and hardware context are recorded in `docs/cpp-port-notes.md`.

## Golden-trace provenance

`scripts/export_golden_traces.py` is retained solely to reproduce parity
fixtures. It requires a separate checkout of the retired Python oracle pinned
to commit `86527bb8e6ab3185ac7fe30a4d0958eef569f313` and rejects another revision
or local changes under `paralleldrone/`:

```powershell
python .\scripts\export_golden_traces.py `
  --source-root C:\path\to\paralleldronewithoutgazebo `
  --output-dir golden-traces
```

The checked-in manifests also record the oracle commit, configuration, seed,
field layout, timing, and associated raw float32 data. The exporter and the
recording comparison utility are development/provenance tools only.

## Repository layout

- `src/core`, `src/sim`: backend contract, state, controller, and fixed-step simulation
- `src/cpu`, `src/cuda`: CPU/OpenMP and CUDA implementations
- `src/net`: protocol-v1 serialization, WebSocket server, and recorder
- `src/app`: native CLI and scenario runner
- `src/control`: commands, groups, missions, operational telemetry/events, and sidecars
- `src/render`: replay/live sources, native GL renderer, tactical map, environment packs, and editor
- `assets`: Git LFS-backed drone, terrain, sky, and obstacle assets
- `tests`: native unit, parity, protocol, renderer, editor, and retirement tests
- `bench`: native benchmark workload
- ```````benchmark`: plotting-only post-processing
- `scripts`: golden-trace provenance and recording comparison tools

Simulation port phases 0–7 and native-renderer phases R0–R11 are complete.
Detailed parity results, benchmark measurements, known source-behavior
conflicts, and acceptance evidence are preserved in `docs/cpp-port-notes.md`.
``````