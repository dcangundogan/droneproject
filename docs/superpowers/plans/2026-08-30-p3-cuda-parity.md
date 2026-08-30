# P3 CPU/CUDA Parity Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the production CPU and CUDA end-to-end paths execute the same reduced-order controller, physics, target, obstacle, crash, formation, mission, and GCS semantics, then produce an evidence-backed GO/NO-GO decision at N=25, 100, 2,000, and 10,000.

**Architecture:** Public `Simulation` remains the authoritative facade and implements a new backend-independent `ISwarmControl` command surface. It delegates full-model stepping and state access to CPU and CUDA `ISimulationBackend` implementations while the historical `ISwarmBackend` remains the P1 simplified microbenchmark. A dedicated `p3_parity_core` recompiles the CPU reference under `/fp:strict` without changing the production `swarm_core` objects measured by P1; CUDA parity kernels use `--fmad=false --prec-div=true --prec-sqrt=true`.

**Tech Stack:** C++20, CUDA 12.9/NVCC, MSVC 19.44, CMake/CTest, Catch2 3, PowerShell, Python 3 standard library under `paper/tools/` only.

**Spec:** `docs/cuda-parity-architecture.md`

## Global Constraints

- Do not change the committed position, velocity, target, telemetry, discrete, horizon, or threshold-margin gates in `docs/cuda-parity-architecture.md`.
- Preserve the production `swarm_core` floating-point flags and the reproducibility of `out/p1-cpu-end-to-end-release.csv`; `/fp:strict` applies only to `p3_parity_core`.
- Preserve seed-42 initialization byte-for-byte and keep all current CPU golden-trace thresholds and fixtures unchanged.
- Both full-model backends run one 0.020 s controller tick followed by exactly five 0.004 s reduced-order physics substeps.
- `FrameView` is host-only. CUDA rendering continues through `DeviceSwarmView`; no render frame waits for full-state readback.
- Preserve the 0.3 m strict legacy crash trigger and symmetric cascade masking. The 0.654 m conservative contact threshold remains analysis-only.
- Crash parity is established by margin-safe semantic fixtures; scale cells are crash-free and cannot be cited as collision-statistics validation. Carry claim C15 into P3 evidence and manuscript Limitations.
- Run every CPU/CUDA parity comparison from one `windows-cuda` build and one process. `dev` and `windows-msvc` are regression matrices, not sources of parity numbers.
- Stop after small-N evidence if N=25/N=100 fails, is threshold-ambiguous, or its precommitted forecast exceeds a large-cell gate.
- Do not modify renderer packers, shaders, assets, or R0-R11 presentation code. Do not add Python files under `scripts/`. Do not tag, push, or overwrite raw evidence.

---

### Task 1: Isolated strict-reference build contract

**Files:**
- Modify: `CMakeLists.txt`
- Create: `tests/check_p3_fp_flags.cmake`
- Create: `tests/test_p3_reference_build.cpp`

**Interfaces:**
- Produces: `p3_parity_core`, `p3-parity-tests`, and CTest label `p3;parity`; production `swarm_core` remains unchanged.
- Consumes: the existing `swarm_core` source list, Catch2, `DRONE_ENABLE_CUDA`, and `windows-cuda`.

- [ ] **Step 1: Write the failing CMake contract test.** Make `tests/check_p3_fp_flags.cmake` read `CMakeLists.txt` and fail unless it finds a distinct `p3_parity_core`, `/fp:strict` scoped to that target, `--fmad=false`, `--prec-div=true`, and `--prec-sqrt=true` scoped to CUDA simulation kernels. Also fail if `/fp:strict` appears in `target_compile_options(swarm_core ...)`.

  ```cmake
  file(READ "${SOURCE_DIR}/CMakeLists.txt" cmake_text)
  foreach(required "p3_parity_core" "/fp:strict" "--fmad=false"
                   "--prec-div=true" "--prec-sqrt=true")
    if(NOT cmake_text MATCHES "${required}")
      message(FATAL_ERROR "missing P3 FP contract: ${required}")
    endif()
  endforeach()
  if(cmake_text MATCHES "target_compile_options\\(swarm_core[^)]*/fp:strict")
    message(FATAL_ERROR "P1 production swarm_core must retain its FP flags")
  endif()
  ```

- [ ] **Step 2: Register and run the contract test to verify RED.**

  Run: `cmake --build --preset windows-cuda --config Release && ctest --preset windows-cuda -R p3_fp_flags --output-on-failure`

  Expected: FAIL because the separate target and flags do not exist.

- [ ] **Step 3: Factor the current core source list without changing production compilation.** Put the existing entries in `DRONE_CORE_SOURCES`, keep `add_library(swarm_core ${DRONE_CORE_SOURCES})` and all current production options/linkage, and add `p3_parity_core` only inside `DRONE_ENABLE_CUDA AND DRONE_BUILD_TESTS`. Compile the same model/control sources into the parity library with:

  ```cmake
  target_compile_options(p3_parity_core PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:/fp:strict>)
  set_property(SOURCE src/cuda/simulation_kernels.cu APPEND PROPERTY
    COMPILE_OPTIONS --fmad=false --prec-div=true --prec-sqrt=true)
  ```

  Do not add the not-yet-created CUDA simulation source until Task 3; initially the flag contract is present and the strict target builds the CPU reference.

- [ ] **Step 4: Add a strict-reference smoke test.** In `test_p3_reference_build.cpp`, construct seed-42 `Simulation(25)`, assert the first and last pinned spawn coordinates used by `tests/test_seeded_initialization.cpp`, run one takeoff tick, and assert time is exactly `0.02F`. Build it only in `p3-parity-tests` linked to `p3_parity_core`, never to `swarm_core`.

- [ ] **Step 5: Verify GREEN and P1 target isolation.**

  Run: `cmake --build --preset windows-cuda --config Release --target swarm-benchmark p3-parity-tests && ctest --preset windows-cuda -R "(p3_fp_flags|P3 strict reference)" --output-on-failure`

  Expected: PASS. Inspect `out/build/windows-cuda/swarm_core.dir/Release/*.tlog` and `p3_parity_core.dir/Release/*.tlog`; only the latter command lines contain `/fp:strict`.

- [ ] **Step 6: Run unchanged CPU reference gates in both production and strict targets.** Add existing golden support and a strict takeoff/formation trace case to `p3-parity-tests`; do not edit fixture data or thresholds.

  Run: `ctest --preset windows-cuda -R "(phase3|golden|seeded|P3 strict)" --output-on-failure`

  Expected: production and strict-reference cases pass with exact seed-42 discrete state and the existing `rms <= 0.05` Python-reference gate.

- [ ] **Step 7: Commit.**

  ```powershell
  git add CMakeLists.txt tests/check_p3_fp_flags.cmake tests/test_p3_reference_build.cpp
  git commit -m "build(parity): isolate strict CPU reference target"
  ```

### Task 2: Backend-independent control surface and authoritative facade

**Files:**
- Create: `src/sim/control_surface.hpp`
- Create: `src/sim/simulation_backend.hpp`
- Modify: `src/sim/simulation.hpp`
- Modify: `src/sim/simulation.cpp`
- Modify: `src/control/command_center.hpp`
- Modify: `src/control/command_center.cpp`
- Modify: `src/app/scenario.hpp`
- Modify: `src/app/scenario.cpp`
- Create: `tests/test_control_surface.cpp`
- Modify: `tests/test_command_center.cpp`
- Modify: `tests/test_scenario.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `FormationKind`, `TransitionPhase`, `ISwarmControl`, and internal `ISimulationBackend`; `CommandCenter::tick(ISwarmControl&, double)`.
- Consumes: `CompletionGate`, `CompletionResult`, `Obstacle`, `SwarmState`, `DeviceSwarmView`, and existing subset command semantics.

- [ ] **Step 1: Write a failing fake-surface command test.** Implement a minimal `RecordingControl : ISwarmControl` in `tests/test_control_surface.cpp`. Queue one request of every `CommandType`, tick the center, and assert the exact surface method, indices, and parameters. Name the production change that makes it fail: replacing `Simulation&` in `CommandCenter::tick/execute` with `ISwarmControl&`.

  ```cpp
  class RecordingControl final : public drone::ISwarmControl {
  public:
      std::size_t drone_count() const noexcept override { return count; }
      void takeoff(std::span<const std::size_t> ids, float altitude) override;
      // Implement every command method by recording one Call.
      drone::CompletionResult completion(
          std::span<const std::size_t>, const drone::CompletionGate&) override;
      drone::TransitionPhase transition_phase() const noexcept override;
      double simulation_time() const noexcept override;
  };
  ```

- [ ] **Step 2: Run RED.**

  Run: `cmake --build --preset dev && ctest --preset dev -R "(control_surface|command center)" --output-on-failure`

  Expected: compilation fails because `ISwarmControl` does not exist.

- [ ] **Step 3: Define the surface with no state-view leakage.** Move `FormationKind` and `TransitionPhase` out of the concrete class into `control_surface.hpp`. Include subset-aware command methods, `completion`, `transition_phase`, `simulation_time`, and `drone_count`; do not include `state()`, `FrameView`, or device pointers.

- [ ] **Step 4: Make `Simulation` implement the surface and preserve its public defaults.** Keep `Simulation(count, NeighborSearch, seed)` as CPU shorthand and add:

  ```cpp
  Simulation(std::size_t count, BackendKind backend,
             NeighborSearch search = NeighborSearch::spatial_grid,
             std::uint64_t seed = 42U);
  ```

  At this task, reject `BackendKind::cuda` with a clear logic error until Task 3 supplies the backend. Delegate completion to existing `completion_reached(state(), ...)` and preserve current transition ordering.

- [ ] **Step 5: Refactor `CommandCenter` and `ScenarioRunner`.** `CommandCenter` calls only `ISwarmControl`. `ScenarioRunner` builds `all_indices_` from `drone_count()` and calls `completion()` instead of reading `Simulation::state()`. Keep command timeout/dwell/tick behavior unchanged.

- [ ] **Step 6: Run GREEN plus CPU regressions.**

  Run: `cmake --build --preset dev && ctest --preset dev -R "(control_surface|command center|scenario|phase3|golden|seeded|allocation)" --output-on-failure`

  Expected: PASS with unchanged CPU traces and command completion ticks.

- [ ] **Step 7: Commit.**

  ```powershell
  git add CMakeLists.txt src/sim/control_surface.hpp src/sim/simulation_backend.hpp src/sim/simulation.hpp src/sim/simulation.cpp src/control/command_center.hpp src/control/command_center.cpp src/app/scenario.hpp src/app/scenario.cpp tests/test_control_surface.cpp tests/test_command_center.cpp tests/test_scenario.cpp
  git commit -m "refactor(control): add backend-independent simulation surface"
  ```

### Task 3: CUDA full-model state, deterministic grid, APF controller, and cadence

**Files:**
- Create: `src/cuda/simulation_backend_cuda.hpp`
- Create: `src/cuda/simulation_backend_cuda.cu`
- Create: `src/cuda/simulation_kernels.hpp`
- Create: `src/cuda/simulation_kernels.cu`
- Create: `src/cuda/simulation_grid.hpp`
- Create: `src/cuda/simulation_grid.cu`
- Modify: `src/sim/simulation.cpp`
- Create: `tests/test_cuda_simulation_controller.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `make_cuda_simulation_backend(...)`, device `SimulationBuffers`, deterministic `(bucket, drone_index)` ordering, and one APF control launch per 0.020 s tick.
- Consumes: `ISimulationBackend`, `SimulationConfig`, common initialized `SwarmState`, targets, speed limits, obstacles, and the approved ControllerCpu expression order.

- [ ] **Step 1: Write the failing one-tick controller tests.** In the strict `p3-parity-tests` target, build CPU and CUDA simulations from identical hand-authored states for attraction-only, perpendicular damping, pair repulsion, closing-rate boost, speed-limit clamp, and deadband. Run controller computation without physics through a test-only backend seam and compare command components with `<= 1e-6F` for these isolated cases.

- [ ] **Step 2: Write the failing deterministic-grid test.** Place indices in colliding hash buckets, build the CUDA simulation grid 20 times, read back sorted indices explicitly in the test, and require identical `(bucket, increasing index)` order on every run and equality with `SpatialGridCpu` traversal.

- [ ] **Step 3: Run RED.**

  Run: `cmake --build --preset windows-cuda --config Release --target p3-parity-tests && ctest --preset windows-cuda -R "P3 (controller|grid)" --output-on-failure`

  Expected: compilation fails because full-model CUDA types do not exist.

- [ ] **Step 4: Add RAII device buffers and exact initialization upload.** Allocate positions/velocities plus roll, pitch, motors, battery, armed/crashed, targets, velocity commands, speed limits, home/cruise, transitions, and crash scratch. Upload the common seed-aware initialized state. Do not reuse `initialize_benchmark_workload`.

- [ ] **Step 5: Implement deterministic grid construction.** Preallocate CUB radix-sort temporary storage during reset. Sort key/value pairs by bucket with original drone index as the stable value order; preserve CPU neighbor-cell visitation and increasing candidate index. No allocations occur in build or step.

- [ ] **Step 6: Port controller terms in approved order.** Use explicit intermediate variables mirroring `ControllerCpu::compute`, `sqrtf` with `--prec-sqrt=true`, and the same clamps/denominator constants. Include per-drone target and speed buffers. Do not call the existing boids `launch_swarm_step` or tune constants.

- [ ] **Step 7: Enforce cadence in the backend seam.** `Simulation::step()` launches control once, leaves commands stable, and records five pending physics substeps for Task 4. A test hook reports `control_launches == 1` and `physics_launches == 5`; until Task 4, the physics launch may be a no-op kernel that makes the test fail on state transition but passes call-count assertions only after the real kernel lands.

- [ ] **Step 8: Run GREEN for controller/grid and strict CPU gates.**

  Run: `ctest --preset windows-cuda -R "(P3 controller|P3 grid|P3 strict|seeded)" --output-on-failure`

  Expected: controller/grid cases pass; no production CUDA renderer test changes.

- [ ] **Step 9: Commit.**

  ```powershell
  git add CMakeLists.txt src/cuda/simulation_backend_cuda.hpp src/cuda/simulation_backend_cuda.cu src/cuda/simulation_kernels.hpp src/cuda/simulation_kernels.cu src/cuda/simulation_grid.hpp src/cuda/simulation_grid.cu src/sim/simulation.cpp tests/test_cuda_simulation_controller.cpp
  git commit -m "feat(cuda): port deterministic APF controller"
  ```

### Task 4: Equivalent reduced-order CUDA physics

**Files:**
- Modify: `src/cuda/simulation_kernels.hpp`
- Modify: `src/cuda/simulation_kernels.cu`
- Modify: `src/cuda/simulation_backend_cuda.cu`
- Create: `tests/test_cuda_simulation_physics.cpp`

**Interfaces:**
- Produces: `launch_reduced_order_physics(..., float dt)` called exactly five times with `dt = 0.004F`.
- Consumes: device state and velocity commands from Task 3 plus `SimulationConfig` constants.

- [ ] **Step 1: Write failing isolated physics tests.** Mirror `tests/test_physics.cpp` for unarmed fall/ground clamp, armed hover motor lag, horizontal thrust-tilt, quadratic drag, XY/Z velocity clamps, battery decrement, and roll/pitch filtering. Compare CPU strict and CUDA after one and five substeps; assert armed/crashed exactly and continuous components within `1e-6` for the isolated single-drone cases.

- [ ] **Step 2: Run RED.**

  Run: `ctest --preset windows-cuda -R "P3 physics" --output-on-failure`

  Expected: FAIL because the CUDA substep is absent/no-op.

- [ ] **Step 3: Port `PhysicsEngine::step` expression-for-expression.** Preserve alpha, thrust coefficient, common-motor average, ground effect, thrust components, drag, velocity clamps, position integration, battery update, ground clamp, and cosmetic attitude filter order. Use the device `armed` flag when calculating thrust and battery.

- [ ] **Step 4: Verify five-substep state and time.** Add a two-drone test that runs one public `Simulation::step()` and requires `time == 0.02F`, one control launch, five physics launches, and measured position/velocity against strict CPU.

- [ ] **Step 5: Run GREEN and regressions.**

  Run: `ctest --preset windows-cuda -R "(P3 physics|physics|phase3|golden)" --output-on-failure`

  Expected: PASS with unchanged production CPU golden output.

- [ ] **Step 6: Commit.**

  ```powershell
  git add src/cuda/simulation_kernels.hpp src/cuda/simulation_kernels.cu src/cuda/simulation_backend_cuda.cu tests/test_cuda_simulation_physics.cpp
  git commit -m "feat(cuda): port reduced-order physics transition"
  ```

### Task 5: Target, speed, transition, and obstacle uploads

**Files:**
- Modify: `src/sim/simulation.hpp`
- Modify: `src/sim/simulation.cpp`
- Modify: `src/sim/obstacles.cpp`
- Modify: `src/sim/formations.cpp`
- Modify: `src/sim/subset_control.cpp`
- Modify: `src/sim/transitions.cpp`
- Modify: `src/sim/simulation_backend.hpp`
- Modify: `src/cuda/simulation_backend_cuda.cu`
- Modify: `src/cuda/simulation_kernels.hpp`
- Modify: `src/cuda/simulation_kernels.cu`
- Create: `tests/test_cuda_simulation_uploads.cpp`

**Interfaces:**
- Produces: monotonically increasing `target_generation`, `speed_generation`, `transition_generation`, and `obstacle_generation`; CUDA cached uploaded generations.
- Consumes: normalized `Obstacle`, common formation assignment arrays, and command-time control snapshots.

- [ ] **Step 1: Write failing generation/upload-count tests.** Use a backend diagnostic counter available only to tests. Assert reset uploads once, ten unchanged ticks upload zero additional target/obstacle bytes, replacing identical-normalized obstacles increments once by policy, a waypoint increments target generation once, and speed/formation changes touch only their declared buffers.

- [ ] **Step 2: Write failing obstacle controller fixtures.** Cover box/sphere/cylinder roof adjustment, present SDF, lookahead minimum, penetration evacuation, approach boost, tangent projection, fallback sign, and obstacle order. Compare strict CPU/CUDA command outputs before physics.

- [ ] **Step 3: Run RED.**

  Run: `ctest --preset windows-cuda -R "P3 (uploads|obstacle controller)" --output-on-failure`

  Expected: FAIL because generations and full CUDA obstacle APF do not exist.

- [ ] **Step 4: Add common generation ownership.** Increment host generations only from state-changing facade methods. `ISimulationBackend::apply_control_updates(const ControlUpdate&)` receives immutable spans plus generations; CUDA owns capacity and cached generation values. Allocate outside `step()` when capacity grows.

- [ ] **Step 5: Port obstacle data and SDF helpers.** Define a POD device obstacle matching normalized type/center/extents/radius/half-height. Port the CPU SDF evaluation and roof logic without changing obstacle order or constants; integrate it at the approved controller point.

- [ ] **Step 6: Implement command-time control snapshots.** Hold/waypoint/formation operations that depend on current positions call an explicitly named synchronized control snapshot, never `FrameView`. Common host formation assignment then uploads target and transition arrays once.

- [ ] **Step 7: Run GREEN plus CPU obstacle/formation regressions.**

  Run: `ctest --preset windows-cuda -R "(P3 uploads|P3 obstacle|obstacles|trajectory|formation|allocation)" --output-on-failure`

  Expected: PASS; warmed CPU and CUDA step/upload paths allocate zero host heap memory.

- [ ] **Step 8: Commit.**

  ```powershell
  git add src/sim/simulation.hpp src/sim/simulation.cpp src/sim/obstacles.cpp src/sim/formations.cpp src/sim/subset_control.cpp src/sim/transitions.cpp src/sim/simulation_backend.hpp src/cuda/simulation_backend_cuda.cu src/cuda/simulation_kernels.hpp src/cuda/simulation_kernels.cu tests/test_cuda_simulation_uploads.cpp
  git commit -m "feat(cuda): add target and obstacle model uploads"
  ```

### Task 6: Crash propagation and device transition semantics

**Files:**
- Modify: `src/cuda/simulation_kernels.hpp`
- Modify: `src/cuda/simulation_kernels.cu`
- Modify: `src/cuda/simulation_backend_cuda.cu`
- Modify: `src/sim/simulation.cpp`
- Create: `tests/test_cuda_crash_semantics.cpp`
- Create: `tests/test_cuda_transition_semantics.cpp`

**Interfaces:**
- Produces: pre-mask candidate/apply crash kernels and device transition advancement after the fifth physics substep.
- Consumes: deterministic grid, device obstacles/SDF, transition layers/targets, `collision_radius = 0.3F`.

- [ ] **Step 1: Write failing margin-safe crash fixtures.** Use H=0.02 bounds to place live/live pairs safely below and above 0.3 m, obstacle SDF safely below and above zero, a wreck/live pair, and a three-drone cascade arrangement. Require exact crashed/armed bytes and zero velocities/motors after apply.

- [ ] **Step 2: Write the failing symmetric-mask test.** Initialize A already wrecked, B live within 0.3 m of A, and C live within 0.3 m of B. Assert neither B nor C crashes from the wreck/live contact. In a separate all-live B/C case, assert both enter together. Name `Simulation::detect_crashes` two-phase masking as the production behavior under test.

- [ ] **Step 3: Write failing transition phase tests.** Pin elevate→move→descend→none thresholds, crashed-drone skipping, layer gating, target updates, and exact phase tick against CPU for grid and helix subsets.

- [ ] **Step 4: Run RED.**

  Run: `ctest --preset windows-cuda -R "P3 (crash|transition)" --output-on-failure`

  Expected: FAIL because CUDA crash and transition kernels are absent.

- [ ] **Step 5: Implement candidate/apply crash stages.** Candidate reads the immutable pre-tick crash mask and atomically sets a separate byte candidate array for symmetric live/live pairs and present obstacle penetration. Apply disarms and zeroes velocity/motors. Clear candidates without allocation each tick.

- [ ] **Step 6: Implement transition advancement at the CPU ordering point.** After crash apply, evaluate the current phase using device state, skip crashed drones identically, update device targets, and expose the small phase scalar to completion/telemetry without full-state readback.

- [ ] **Step 7: Run GREEN and CPU crash regressions.**

  Run: `ctest --preset windows-cuda -R "(P3 crash|P3 transition|crash|simulation grid|phase3)" --output-on-failure`

  Expected: PASS with exact discrete state in semantic fixtures.

- [ ] **Step 8: Commit.**

  ```powershell
  git add src/cuda/simulation_kernels.hpp src/cuda/simulation_kernels.cu src/cuda/simulation_backend_cuda.cu src/sim/simulation.cpp tests/test_cuda_crash_semantics.cpp tests/test_cuda_transition_semantics.cpp
  git commit -m "feat(cuda): add crash and transition semantics"
  ```

### Task 7: Unified CommandCenter, scenarios, headless runner, and LiveSource

**Files:**
- Modify: `src/control/command_center.cpp`
- Modify: `src/app/scenario.cpp`
- Modify: `src/app/experiment.cpp`
- Modify: `src/app/main.cpp`
- Modify: `src/render/live/source.hpp`
- Modify: `src/render/live/source.cpp`
- Modify: `tests/test_command_center.cpp`
- Modify: `tests/test_scenario.cpp`
- Modify: `tests/test_experiment.cpp`
- Modify: `tests/test_live_source.cpp`

**Interfaces:**
- Produces: one full-model 0.020 s path for CPU/CUDA in live and headless modes; CUDA `commands_available() == true` only after the facade exists.
- Consumes: Tasks 2-6 plus current command recording/playback and mission APIs.

- [ ] **Step 1: Write failing CUDA command sequence tests.** In `p3-parity-tests`, run identical takeoff→speed→waypoint→formation→return-home→land requests on strict CPU and CUDA. Assert exact command IDs, statuses, affected counts, transition phases, mission step, failure kind, and completion tick.

- [ ] **Step 2: Write failing `LiveSource` CUDA behavior tests.** Assert CUDA accepts obstacles and commands, advances only complete 0.020 s ticks, increments `steps()` by five per tick, exposes a non-null `DeviceSwarmView`, and returns a host `FrameView` with null state pointers without initiating readback.

- [ ] **Step 3: Write failing headless CUDA scripted test.** Remove the expected prohibition and run `drone-sim --backend gpu --scenario patrol --sim-duration 0.10`; assert five full-model ticks and successful metadata rather than the old 0.004 s simplified loop.

- [ ] **Step 4: Run RED.**

  Run: `ctest --preset windows-cuda -R "(P3 command|live source|runner.*cuda)" --output-on-failure`

  Expected: FAIL because live/headless CUDA still use or prohibit the simplified backend.

- [ ] **Step 5: Replace `LiveSource` dual ownership.** Remove `backend_` and the `simulation_ != nullptr` branches. Construct `Simulation(count, backend)`, tick playback/center/facade identically, and leave rendering selection to `current()` versus `device_state()`.

- [ ] **Step 6: Unify headless execution.** `tick_seconds_for(BackendKind::cuda)` becomes `0.02` for end-to-end execution. `main.cpp` constructs `Simulation` and `ScenarioRunner` for both backends. Retain the historical 0.02 simplified cadence only inside benchmark mode and its documentation.

- [ ] **Step 7: Enable command recording/playback messages for CUDA.** Remove CPU-only error text, but keep commands unavailable if the backend reports unhealthy. Do not change UI layout or renderer behavior.

- [ ] **Step 8: Run GREEN plus recording/mission regressions.**

  Run: `ctest --preset windows-cuda -R "(P3 command|live source|scenario|mission|command recording|experiment|runner)" --output-on-failure`

  Expected: PASS with exact command lifecycle.

- [ ] **Step 9: Commit.**

  ```powershell
  git add src/control/command_center.cpp src/app/scenario.cpp src/app/experiment.cpp src/app/main.cpp src/render/live/source.hpp src/render/live/source.cpp tests/test_command_center.cpp tests/test_scenario.cpp tests/test_experiment.cpp tests/test_live_source.cpp
  git commit -m "feat(parity): unify live and headless command paths"
  ```

### Task 8: Asynchronous operational readback and zero-copy preservation

**Files:**
- Modify: `src/sim/simulation_backend.hpp`
- Modify: `src/sim/simulation.hpp`
- Modify: `src/sim/simulation.cpp`
- Modify: `src/cuda/simulation_backend_cuda.cu`
- Modify: `src/render/live/source.cpp`
- Modify: `src/core/backend.hpp`
- Create: `tests/test_cuda_operational_readback.cpp`
- Modify: `tests/test_live_source.cpp`
- Modify: `tests/test_step_allocations.cpp`

**Interfaces:**
- Produces: `begin_state_readback`, `state_readback_ready`, `finish_state_readback`, and latest completed host snapshot on the full-model facade.
- Consumes: pinned double buffers, CUDA events/stream, `OperationsMonitor`, and `DeviceSwarmView`.

- [ ] **Step 1: Write failing nonblocking readback tests.** Start readback, require `LiveSource::current()` and `device_state()` to return without calling `cudaEventSynchronize`, poll readiness, finish into a complete `SwarmState`, and verify all parity fields including targets, motors, armed, and crashed.

- [ ] **Step 2: Write the failing stale-snapshot operational test.** Force the copy event not-ready, call `prepare_operations()`/`refresh_operations()`, and assert the render tick continues and telemetry retains the prior snapshot. Once ready, assert the next 0.25 s refresh consumes the new one.

- [ ] **Step 3: Run RED.**

  Run: `ctest --preset windows-cuda -R "P3 (readback|zero-copy)" --output-on-failure`

  Expected: FAIL because the full-model backend has no async snapshot.

- [ ] **Step 4: Implement double-buffered pinned readback.** Preallocate two complete host staging sets and two CUDA events. Copy every operational/parity field on a non-render stream, publish only completed buffers, and never overwrite the currently exposed snapshot.

- [ ] **Step 5: Route telemetry and inspection.** `LiveSource::prepare_operations()` uses the facade async trio. Ordinary `drone(index)` reads the newest completed snapshot and may report unavailable before the first completion; it does not issue a per-drone synchronous copy. Explicit test/evidence synchronization remains a separate API.

- [ ] **Step 6: Verify allocation and renderer boundaries.** Extend the allocation probe through warmed CUDA control/physics/upload initiation. Add assertions that `FrameView` never contains device pointers and that existing CUDA renderer tests still consume the same `DeviceSwarmView` layout.

- [ ] **Step 7: Run GREEN and renderer-relevant regressions.**

  Run: `ctest --preset windows-cuda -R "(P3 readback|P3 zero-copy|allocation|instances|selection|tactical map|live source)" --output-on-failure`

  Expected: PASS with zero warmed host allocations and no render-frame synchronization.

- [ ] **Step 8: Commit.**

  ```powershell
  git add src/sim/simulation_backend.hpp src/sim/simulation.hpp src/sim/simulation.cpp src/cuda/simulation_backend_cuda.cu src/render/live/source.cpp src/core/backend.hpp tests/test_cuda_operational_readback.cpp tests/test_live_source.cpp tests/test_step_allocations.cpp
  git commit -m "feat(cuda): add asynchronous operational state readback"
  ```

### Task 9: Precommitted parity math, threshold guards, and raw CSV

**Files:**
- Create: `src/core/parity_gate.hpp`
- Create: `src/core/parity_gate.cpp`
- Create: `tests/test_parity_gate.cpp`
- Create: `tests/test_cuda_end_to_end_parity.cpp`
- Create: `src/app/p3_parity_main.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `position_rms_bound(H)`, `position_max_bound(H)`, `pair_margin(H)`, `sdf_margin(H)`, `ParityCheckpoint`, `ParityOutcome`, and `p3-parity-acceptance.exe`.
- Consumes: synchronized strict CPU/CUDA states, telemetry snapshots, identical command script, and architecture-fixed horizons/tolerances.

- [ ] **Step 1: Write exact hand-calculated bound tests.** Assert values at H=0, 0.02, 1, 10, 60, and 61.25 for:

  ```cpp
  B_rms = std::min(0.050, 0.001 + 0.0008 * H);
  B_inf = std::min(0.050, 2.0 * B_rms);
  M_pair = 2.0 * B_inf + 0.0001;
  M_sdf = B_inf + 0.0001;
  ```

  Include the long-horizon assertion that max-error is the binding 0.05 m gate.

- [ ] **Step 2: Write threshold classification tests.** Cover just outside/inside/equal guard bands for 0.3 m pair crash, 0 m obstacle SDF, 2.0 m warning pairs, and 8.0 m exact-separation availability. Assert a discrete mismatch is FAIL everywhere; equal bytes inside a band are `threshold_ambiguous`; crash ambiguity latches through all later checkpoints.

- [ ] **Step 3: Run RED.**

  Run: `cmake --build --preset windows-cuda --config Release && ctest --preset windows-cuda -R "(parity gate|threshold)" --output-on-failure`

  Expected: compilation fails because parity-gate functions do not exist.

- [ ] **Step 4: Implement the gate as immutable constants.** Keep formulas in one production-independent core file used by tests and acceptance writer. Do not accept command-line tolerance overrides. Compute RMS in double, maximum Euclidean position error, per-field maxima, exact mismatch counts, guard-band coverage, and latched ambiguity.

- [ ] **Step 5: Write the failing end-to-end N=25 short test.** Initialize strict CPU/CUDA with seed 42, identical default obstacles, and one fixed command script. Sample H=0.02, 0.10, and 1 s. Require every measured value be emitted even on failure and assert the test process exits nonzero for an injected divergence.

- [ ] **Step 6: Implement `p3-parity-acceptance`.** Required options are `--drones`, `--horizon`, `--seed`, `--scenario`, `--csv`, and `--metadata`. Permit only architecture-listed N/H pairs. Emit immutable `p3-parity-v1` rows containing measured values, bounds, ratios, margins, ambiguity/mismatch fields, elapsed CPU/CUDA wall costs, and outcome. Metadata records exact command, commit/status, hardware/toolchain, preset, and FP flags.

- [ ] **Step 7: Run GREEN and malformed-output tests.**

  Run: `ctest --preset windows-cuda -R "(parity gate|threshold|P3 end-to-end)" --output-on-failure`

  Expected: PASS; injected divergence and ambiguity fixtures fail for the expected reason.

- [ ] **Step 8: Commit.**

  ```powershell
  git add CMakeLists.txt src/core/parity_gate.hpp src/core/parity_gate.cpp tests/test_parity_gate.cpp tests/test_cuda_end_to_end_parity.cpp src/app/p3_parity_main.cpp
  git commit -m "test(parity): add fixed numeric and threshold gates"
  ```

### Task 10: Small-N acceptance, divergence forecast, and early NO-GO

**Files:**
- Create: `scripts/p3_acceptance.ps1`
- Create: `paper/tools/p3_divergence_forecast.py`
- Create: `paper/tools/test_p3_divergence_forecast.py`
- Create: `tests/check_p3_acceptance.cmake`
- Modify: `CMakeLists.txt`
- Create during execution: `docs/evidence/p3-raw/n-25/parity.csv`
- Create during execution: `docs/evidence/p3-raw/n-25/parity.csv.metadata.json`
- Create during execution: `docs/evidence/p3-raw/n-100/parity.csv`
- Create during execution: `docs/evidence/p3-raw/n-100/parity.csv.metadata.json`
- Create during execution: `docs/evidence/p3-divergence-forecast.md`

**Interfaces:**
- Produces: tested forecast tool, staged PowerShell gate, immutable small-N raw evidence, and the pre-large-cell forecast record.
- Consumes: `p3-parity-acceptance.exe`, H=60 s small cells, epsilon `1e-9 m`, and the fixed forecast equation in the architecture.

- [ ] **Step 1: Write forecast fixture tests first.** Hand-calculate q and N=2,000/N=10,000 forecasts for zero, equal, increasing, and decreasing N=25→100 errors. Assert q is clamped at zero, epsilon is exactly `1e-9`, H=10 feeds N=2,000, H=2 feeds N=10,000, and forecast equality with a bound is allowed because the gates are inclusive.

- [ ] **Step 2: Run RED.**

  Run: `python paper/tools/test_p3_divergence_forecast.py`

  Expected: FAIL because the forecast tool does not exist.

- [ ] **Step 3: Implement a strict-schema standard-library forecast tool.** Reject duplicate/missing checkpoints, wrong N/H, nonfinite values, non-PASS small cells, threshold ambiguity, and unknown schema/columns. Write a new forecast Markdown/CSV artifact; never mutate raw input.

- [ ] **Step 4: Write the failing orchestration test.** Use fake acceptance/forecast commands to prove N=25 runs before N=100, both complete before forecast, and neither large command executes when a small cell or forecast is red/ambiguous. Prove output aliases and existing raw paths are rejected.

- [ ] **Step 5: Implement `p3_acceptance.ps1`.** Build `windows-cuda`, run targeted semantic and allocation tests, run N=25/H=60 and N=100/H=60, validate raw hashes, generate forecast, then stop with a recorded NO-GO exit if small cells or forecast fail. Large cells require explicit `-ContinueLarge` and a green forecast artifact whose source hashes match current raw files.

- [ ] **Step 6: Run tool/orchestration tests GREEN.**

  Run: `python paper/tools/test_p3_divergence_forecast.py`

  Run: `ctest --preset windows-cuda -R "p3_acceptance" --output-on-failure`

  Expected: PASS without running real large cells.

- [ ] **Step 7: Run real small-N acceptance.**

  Run: `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw`

  Expected: N=25 and N=100 raw files plus forecast record. If either cell or forecast is not green, record NO-GO and skip Task 11 large runs; do not alter a tolerance or rerun with changed scenarios.

- [ ] **Step 8: Commit the tooling and pre-large evidence checkpoint.**

  ```powershell
  git add CMakeLists.txt scripts/p3_acceptance.ps1 paper/tools/p3_divergence_forecast.py paper/tools/test_p3_divergence_forecast.py tests/check_p3_acceptance.cmake docs/evidence/p3-raw/n-25 docs/evidence/p3-raw/n-100 docs/evidence/p3-divergence-forecast.md
  git commit -m "test(parity): record small-N forecast gate"
  ```

### Task 11: Large-cell progression and final GO/NO-GO evidence

**Files:**
- Create during execution if forecast is green: `docs/evidence/p3-raw/n-2000/parity.csv`
- Create during execution if forecast is green: `docs/evidence/p3-raw/n-2000/parity.csv.metadata.json`
- Create during execution if forecast is green: `docs/evidence/p3-raw/n-10000/parity.csv`
- Create during execution if forecast is green: `docs/evidence/p3-raw/n-10000/parity.csv.metadata.json`
- Create: `docs/evidence/p3-cuda-parity.md`
- Modify: `docs/paper-claims.md`

**Interfaces:**
- Produces: the final P3 evidence record and resolved C5 status (`Available` or `Unavailable`).
- Consumes: committed small-N forecast checkpoint, N=2,000/H=10, N=10,000/H=2, full test matrices, hardware manifest, and claim C15 limitation.

- [ ] **Step 1: Revalidate the forecast checkpoint before large execution.** Verify raw SHA-256 hashes, forecast source hashes, commit ancestry, and green result. If P3 is already NO-GO, skip to Step 5 and document the skipped cells.

- [ ] **Step 2: Run N=2,000 and stop immediately on failure/ambiguity.**

  Run: `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw -ContinueLarge -MaximumN 2000`

  Expected: N=2,000/H=10 measured rows. A red or ambiguous cell is final NO-GO; do not run N=10,000.

- [ ] **Step 3: Run N=10,000 only after N=2,000 passes.**

  Run: `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw -ContinueLarge -MaximumN 10000`

  Expected: N=10,000/H=2 measured rows, including actual CPU-reference wall time against the nonbinding planning estimate.

- [ ] **Step 4: Run complete regressions and allocation/zero-copy gates.**

  Run: `cmake --build --preset dev && ctest --preset dev --output-on-failure`

  Run: `cmake --build --preset windows-cuda --config Release && ctest --preset windows-cuda --output-on-failure`

  Expected: additive test counts above P2 baselines, unchanged CPU golden/seed tests, green allocation probes, and unchanged renderer zero-copy behavior.

- [ ] **Step 5: Write evidence faithfully for either branch.** `docs/evidence/p3-cuda-parity.md` includes hardware/toolchain, exact commands, commit and dirty state, raw paths/hashes, precommitted gates, measured values and ratios at every checkpoint, forecast versus actual, threshold coverage/ambiguity, execution costs, all failed/skipped cells, and GO/NO-GO reasoning. State that crash parity comes from semantic fixtures and scale cells are crash-free; cross-reference C15 and add the manuscript Limitations wording.

- [ ] **Step 6: Resolve C5 and never leave it gated.**

  - GO: set C5 to `Available`, cite P3 evidence, and allow “GPU-accelerated closed-loop platform” only with the manifest and tested horizon stated.
  - NO-GO: set C5 to `Unavailable`, cite P3 evidence, and require Methods/Limitations to describe CPU closed-loop and CUDA kinematic/renderer-scale experiments separately.

- [ ] **Step 7: Verify the final tree and absence of tags.**

  Run: `git diff --check`

  Run: `git status --short`

  Run: `git tag --list`

  Expected: only intentional P3 files, no whitespace errors, and still no tags.

- [ ] **Step 8: Commit final evidence and claim resolution.**

  ```powershell
  git add docs/evidence/p3-raw docs/evidence/p3-cuda-parity.md docs/paper-claims.md
  git commit -m "docs(parity): record P3 GO NO-GO decision"
  ```

## Plan self-review

- Every architecture decision maps to a task: facade/control (Task 2), controller/cadence (Task 3), physics (Task 4), uploads/obstacles (Task 5), crash/transitions (Task 6), commands/live/headless (Task 7), async readback (Task 8), tolerances/margins (Task 9), small-N forecast (Task 10), and scale/evidence (Task 11).
- P1 production compilation remains unchanged; strict flags exist only in the dedicated parity target.
- The implementation order matches the controlling P3 prompt.
- Large cells cannot run before a committed small-N forecast, and every early failure leads to a recorded NO-GO instead of tolerance changes.
- The plan adds no unapproved Python under `scripts/`, changes no renderer feature, and creates no tag.
