# paralleldrone native

Native C++20 port of `paralleldronewithoutgazebo`. Phases 0 through 2 provide
the build/parity harness, CPU float32 physics core, and CPU all-pairs controller.

## Build

Dependencies are pinned and fetched through CPM: Catch2 is the test framework,
and picojson is the small manifest parser used only by the parity harness.
Catch2 was selected for its compact CMake integration and test discovery.

```powershell
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

The `windows-msvc`, `linux-gcc`, and `sanitizers` presets cover the primary
MSVC build, Linux/GCC build, and ASan+UBSan test configuration respectively.

## Golden traces

The exporter runs the existing Python checkout as the oracle. Its defaults
produce 20 simulated seconds for N=25, 100, and 1000 across takeoff/hover, all
seven formations, a formation transition, obstacle waypoint flight, and an
induced crash cascade.

```powershell
.\path\to\python.exe scripts\export_golden_traces.py `
  --source-root C:\path\to\paralleldronewithoutgazebo `
  --output-dir golden-traces
```

Each manifest records source revision/dirty state, exact simulation config,
field offsets, dimensions, timing, seed, and the associated raw little-endian
float32 binary. `armed` is included in addition to the prompt's required fields
because later parity criteria require exact discrete-state agreement.

Use `--physics-substep` to export the two-frame fixtures used by Phase 1. Tick
zero contains identical engine inputs and tick one contains the Python result
after one `0.004 s` substep.

Phase 2 fixtures isolate the controller from obstacles and crashes. Generate
them with `--scenarios phase2_takeoff_hover phase2_waypoint --drones 25`.
