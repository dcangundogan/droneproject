# Native renderer — phase R3 design

Date: 2026-08-08
Scope: phase R3 (live engine) of `docs/cpp-renderer-prompt.md`.

## Outcome

`drone-view --live` hosts the native swarm backend in the renderer process.
CPU state continues through the persistent-mapped host instance buffers. CUDA
state is packed directly from device positions and velocities into registered
OpenGL instance VBOs. The normal CUDA render path performs no device-to-host
state copy.

The phase also adds a searchable drone list, selected-drone telemetry, and an
orbit-camera follow toggle. CUDA reads back only the explicitly selected
drone's six position/velocity floats; this diagnostic path is inactive during
the zero-copy acceptance run.

## Boundaries

- `ISwarmBackend::device_state()` exposes borrowed, device-resident pointers
  without leaking CUDA types into `swarm_core`'s public headers.
- `LiveSource` owns the backend and advances it at the native 0.004 s physics
  cadence. It exposes a host `FrameView` for CPU and a `DeviceSwarmView` for
  CUDA.
- `CudaInstancePacker` is compiled only in CUDA builds. It registers the three
  LOD VBOs with `cudaGraphicsGLRegisterBuffer`, maps them once per rendered
  frame, classifies/culls/compacts on the GPU, and unmaps before OpenGL draws.
- Compact counts and six indirect commands live in a fourth registered GL
  buffer. OpenGL executes those commands after CUDA unmap, so neither counts
  nor instance data are read by the CPU.
- Replay remains the default source and does not link or initialize CUDA in a
  CPU-only build.

## Timing and acceptance

The profiler gains a `sim` stage. `scripts/r3_acceptance.ps1` runs 10,000 live
drones for 2,100 frames at 2560x1440 with VSync off, discards 300 warm-up
frames, checks the renderer and simulation real-time budgets, and optionally
captures an Nsight Systems trace. The trace must contain no CUDA DtoH memcpy in
the default (unselected) render path.

## Explicit constraints

The CUDA backend is still the port's benchmark/APF workload rather than the
CPU-only mission controller; therefore named scripted scenarios remain
unavailable on CUDA, exactly as in `drone-sim`. R3 does not change simulation
behaviour. Environment hot-swap and obstacle editing remain R4/R5.
