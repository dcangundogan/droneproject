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

A native renderer is now being added as a second application. Its R0 foundation
provides the `drone-view` executable, an OpenGL 4.5 window, replay-driven
instanced drone cubes, z-up camera modes, timing CSV, renderer CLI, shader
infrastructure, and scripted PNG readback. The ImGui HUD is the next R0
increment. The browser viewer and its WebSocket server remain supported and can
run alongside the native window.

## Requirements

- CMake 3.25 or newer
- A C++20 compiler (Visual Studio 2022 on Windows or GCC on Linux)
- Ninja for the `dev`, `linux-gcc`, and `sanitizers` presets
- CUDA Toolkit 12.x for the optional CUDA build
- An OpenGL 4.5-capable driver for `drone-view`

Dependencies are pinned and fetched through CPM. IXWebSocket is the production
transport; the native renderer uses GLFW, glad, Dear ImGui, GLM, and stb_image.
Catch2 and picojson are test-only dependencies. CUDA builds target SM 8.6 and
8.9 by default.

OpenGL was chosen over Vulkan because the swarm renderer is a small number of
instanced draws; Vulkan's additional setup and synchronization surface would
not buy useful throughput for this workload. There is intentionally no second
native graphics backend.

## Build and test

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

Smoke-test the native renderer foundation and save its final frame:

```powershell
.\out\build\dev\drone-view.exe --frames 5 `
  --screenshot .\out\r0-clear.png
```

Run `drone-view --help` for the replay, camera, profiling, and window flags.
For example, render an existing JSONL recording with a deterministic camera and
write its frame timings:

```powershell
.\out\build\dev\drone-view.exe --replay state.jsonl `
  --camera path:orbit --profile out\profile.csv
```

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
- `src/render`: GL-free replay/camera/profiling code and the native GL renderer
- `tests`: native unit, parity, protocol, and retirement acceptance tests
- `bench`: native benchmark workload
- `benchmark`: plotting-only post-processing
- `scripts`: golden-trace provenance and recording comparison tools

Port phases 0–7 are complete. Detailed parity results, benchmark measurements,
known source-behavior conflicts, and acceptance evidence are preserved in
`docs/cpp-port-notes.md`.
