# paralleldrone native

Native C++20 port of `paralleldronewithoutgazebo`. The project is currently at
Phase 0: build skeleton and Python-to-C++ golden trace harness.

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
