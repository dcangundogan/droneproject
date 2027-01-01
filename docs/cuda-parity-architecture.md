# P3 CPU/CUDA Parity Architecture

**Status:** Approved architecture record, before implementation  
**Date:** 2026-08-30  
**Branch:** `p3-cuda-parity`  
**Baseline:** `92d82ef`  
**Controlling requirements:** `docs/p3-cuda-parity-prompt.md` and P3 of
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`

This record fixes the P3 architecture and numeric acceptance limits before any
parity implementation is written. The limits must not be changed after results
are observed. A failed or threshold-ambiguous gate produces a NO-GO decision;
it does not justify loosening a limit.

## 1. Authoritative simulation facade

`Simulation` remains the one authoritative facade for the reduced-order
translational model. It will accept a `BackendKind` while preserving the
current CPU default for source compatibility. It will own model time, command
and formation semantics, obstacle generations, and the selected internal
`ISimulationBackend` implementation.

`LiveSource` will construct exactly one `Simulation` for both CPU and CUDA. Its
fixed-tick loop will always call command playback, `CommandCenter::tick`, and
`Simulation::step`; it will not test `simulation_ != nullptr` or drive the raw
backend triple directly. The headless end-to-end runner will use the same
facade, including scripted CUDA scenarios after the parity gate is implemented.

The existing `ISwarmBackend` remains the deliberately simplified P1 backend
microbenchmark surface. It is not expanded into the full simulation API and
its boids workload is not presented as `Simulation::step`. A separate internal
`ISimulationBackend` distinguishes the complete model from that historical
benchmark workload.

The CPU implementation moves existing `ControllerCpu` and `PhysicsEngine`
ownership behind `ISimulationBackend` without changing their formulas,
constants, order, or five-substep cadence. Any CPU golden-trace change is an
implementation failure.

## 2. Backend-independent command and target surface

`CommandCenter` and `ScenarioRunner` will depend on `ISwarmControl`, not on a
concrete `Simulation` or direct `SwarmState` access. The interface will expose:

- `drone_count()`;
- subset-aware `takeoff`, `land`, `hold_position`, `set_waypoint`,
  `set_altitude`, `set_speed_limit`, `return_home`, and `set_formation`;
- `completion(std::span<const std::size_t>, const CompletionGate&)`;
- `transition_phase()` and `simulation_time()`.

`Simulation` implements `ISwarmControl` and forwards state-changing work to the
selected simulation backend. Global convenience commands resolve to the same
subset operations, so CPU and CUDA cannot acquire separate command semantics.
`CommandCenter::tick(ISwarmControl&, double)` evaluates completion on the same
20 ms control tick on both backends. CUDA completion uses a device reduction
and transfers only its small result; it does not read back full state.

Formation slot construction and deterministic assignment remain common host
code. A formation command may request an explicit command-time control
snapshot to calculate assignment from current positions, then uploads the
resulting transition arrays. This exceptional command operation is separate
from rendering and periodic operational telemetry. It must never be used to
populate a frame.

## 3. Host and device view boundary

`FrameView` contains borrowed host pointers only. A CPU simulation may expose
its resident state through it. A CUDA simulation does not populate `FrameView`
by synchronizing or copying device state; the live renderer continues to use
`DeviceSwarmView` and the existing CUDA-OpenGL pack path.

`DeviceSwarmView` remains opaque in CPU-only translation units and is available
only to consumers that already understand device pointers, principally the
CUDA render packers. No device allocation is represented as `std::span` or as
a host pointer.

There are three intentionally different host access paths:

1. CPU `FrameView`: immediate borrowed host state for rendering.
2. Operational readback: double-buffered pinned memory populated
   asynchronously at the existing 0.25 s cadence. Telemetry and ordinary GCS
   inspection use the newest completed snapshot and never stall a render frame.
3. Explicit synchronization: acceptance tests, headless evidence capture, and
   a formation assignment that genuinely needs current positions. Call sites
   name this cost; `LiveSource::current()` is never one of them.

## 4. Device state and uploads

The CUDA simulation backend owns every device allocation. In addition to
interleaved position and velocity buffers required by the renderer, it owns
device state for roll, pitch, four motors, battery, armed/crashed flags,
velocity commands, per-drone targets, speed limits, home positions, cruise
altitudes, formation offsets and phases, transition layers, crash candidates,
and obstacle data.

`Simulation` owns normalized host obstacles and increments
`obstacle_generation` only when their normalized content is replaced. The CUDA
backend records `uploaded_obstacle_generation`, reallocates only when capacity
must grow outside the hot path, and performs no upload when both generations
match. Target, speed, and transition buffers have equivalent generation or
dirty-range tracking and upload only after a command changes them. Device
transition kernels update device targets without a per-tick host upload.

Initialization is generated once by common seed-aware host code and installed
into either backend. Seed 42 must remain byte-for-byte identical at the initial
state boundary covered by `tests/test_seeded_initialization.cpp`.

## 5. Controller formula equivalence

The CUDA controller ports `ControllerCpu::compute` in this order for every
drone:

1. Derive the obstacle-roof-adjusted target altitude.
2. Compute target error, safe magnitude, normalized direction, braking
   distance, motor-lag allowance, braking velocity, proportional velocity, and
   deadband result.
3. Form the attractive command and remove velocity perpendicular to the target
   direction.
4. Traverse candidate drones in the same deterministic order as CPU. For each
   candidate, compute distance, the 0.05 m safe-distance floor, inverse-distance
   APF magnitude, radial direction, closing rate, approach boost, and vector
   accumulation. Apply the same repulsive speed cap and `+0.001` denominator.
5. Form the attractive-plus-drone-repulsion base vector.
6. Traverse obstacles in normalized host order. Evaluate the same shape SDF at
   present and lookahead positions, select the same minimum distance, distinguish
   present penetration, calculate approach-weighted radial evacuation,
   base-vector deflection, target tangent, velocity-signed fallback tangent,
   proximity-squared tangential magnitude, and component accumulation.
7. Combine terms, apply the per-drone XY speed limit with the same `+0.001`
   denominator, and clamp Z velocity command.

The CUDA grid will sort particles by `(bucket, drone_index)` before traversal.
Equal-bucket accumulation and the dense all-pairs fallback therefore visit
drone indices in CPU order instead of the nondeterministic atomic-scatter order
used by the simplified backend today.

P3 numeric comparison is scoped to one `windows-cuda` build. CPU and CUDA
objects are instantiated in the same dedicated `p3-parity-tests.exe`; results
from the GNU `dev` preset are never compared with Windows CUDA results. The CPU
model and CUDA host code use the same MSVC compiler selected by the preset,
while device code uses that preset's NVCC with the same MSVC host compiler. The
evidence manifest records the exact MSVC, NVCC, CUDA runtime, driver, GPU,
build type, and preset versions.

Floating-point contraction is controlled explicitly in CMake for the parity
model sources. P3 chooses the separate-parity-translation-unit option rather
than changing the production objects measured by P1:

- The production `swarm_core`, `swarm-benchmark`, and normal `swarm_tests`
  targets retain their current MSVC flags. In particular, the
  `ControllerCpu` and `PhysicsEngine` objects called by P1 end-to-end mode are
  not rebuilt with `/fp:strict`; the command and measurements retained in
  `out/p1-cpu-end-to-end-release.csv` remain reproducible under their recorded
  build contract.
- A dedicated `p3_parity_core` target compiles the same CPU simulation sources
  into separate objects for `p3-parity-tests.exe`, with `/fp:strict`. The
  production and parity variants are linked into different executables, so
  their duplicate symbols never coexist in one link.
- NVCC CUDA simulation kernels: `--fmad=false --prec-div=true --prec-sqrt=true`.
- `--use_fast_math` is prohibited for the parity kernels.

This choice preserves P1 performance provenance while still giving the CUDA
formula port a contraction-controlled CPU reference compiled from the same
source revision. It does not assume `/fp:strict` is performance-inert and does
not require a P1 evidence addendum because no P1-measured target receives the
flag. The implementation will add target- and source-scoped CMake options
rather than assume these flags are defaults. A configuration test will fail if
`/fp:strict` or `--fmad=false` is removed from the parity targets. Renderer CUDA
sources retain their existing flags.

## 6. Control cadence

Both implementations execute one controller evaluation at `control_dt =
0.020 s`, followed by exactly five physics updates at `physics_dt = 0.004 s`.
Targets and obstacles are stable for all five substeps. Crash detection and
transition advancement occur after the fifth substep, and model time then
advances by 0.020 s. `LiveSource` consumes wall time only in complete 20 ms
control ticks and increments its public physics-step counter by five.

Tests will assert call counts, timestamps, and state after one control tick and
multiple ticks. The previous CUDA sequence of controller plus kinematic
integration every 4 ms is removed from the end-to-end path; it remains only in
the explicitly named simplified backend benchmark where required by P1.

## 7. Reduced-order physics transition

Each CUDA physics substep preserves the CPU expression sequence:

1. Calculate motor lag `alpha = dt / (motor_time_constant + dt)`.
2. Derive desired acceleration from velocity command, force components, force
   norm, thrust limiting, armed-dependent vertical target thrust, average
   current motor, and the common motor command, which is the square root of the
   clamped thrust fraction (or the fraction itself when
   `legacy_linear_motor_command` is set).
3. Derive RPM, revolutions per second, per-motor thrust, ground-effect ratio and
   cap, total thrust, and thrust components from roll and pitch.
4. Calculate per-component quadratic drag, update velocity, apply XY and Z
   velocity limits, and integrate position.
5. Apply the same armed-dependent battery decrement and ground clamp.
6. Update the cosmetic roll/pitch first-order filters from velocity commands.

This is described only as a reduced-order translational model with motor lag,
quadratic drag, and a thrust-tilt approximation. It is not 6-DoF or
high-fidelity.

## 8. Crash, obstacle, formation, mission, and command semantics

CUDA crash detection uses a pre-tick crash mask and two device stages. The
candidate stage marks both members of any pair whose centre distance is
strictly less than `collision_radius = 0.3 m` only when both were live in the
pre-tick mask; it also marks live drones whose obstacle SDF is strictly below
zero. The apply stage marks candidates crashed, disarms them, and zeroes
velocity and all motors. A wreck/live pair is ignored. Because candidates are
applied together, two live drones enter the crash set symmetrically and cannot
create an order-dependent cascade within the same tick.

Obstacle normalization, SDF formulas, roof handling, and obstacle iteration
order are shared or ported exactly. Formation slot construction, assignment,
layer ordering, transition thresholds, and phase ordering remain common
semantics; the CUDA transition kernel changes targets and phase at the same
post-physics point as CPU.

`CommandCenter` and `ScenarioRunner` use the same `ISwarmControl` completion
surface. Mission step, command status, timeout, dwell, completion tick, and
failure behavior must be identical. No CUDA state-changing GCS command is
advertised as available until all P3 gates pass.

## 9. Precommitted parity fields and tolerances

All continuous limits are inclusive. `H` is total simulated seconds since the
identical initialized state; it does not reset at commands or formation
transitions. Define the position trajectory limits:

```text
B_rms(H) = min(0.050 m, 0.001 m + (0.0008 m/s) * H)
B_inf(H) = min(0.050 m, 2 * B_rms(H))
```

`B_rms` applies to the three-dimensional position RMS over all drones and all
checkpoints up to `H`. `B_inf` applies to the maximum Euclidean position error
of any one drone at the checkpoint. Thus the short-horizon gate is about 1 mm
instead of inheriting a 5 cm allowance immediately. Above approximately
61.25 s, `B_rms` reaches 5 cm, but the simultaneously required 5 cm maximum
per-drone `B_inf` bound is the binding constraint because maximum error is
always at least RMS. The long-horizon gate is therefore tighter than a 5 cm RMS
ceiling by itself.

The parity runner records measured values, the applicable bound, and the
measured/bound ratio at `H = 0.02, 0.10, 1, 2, 5, 10, 30, 60 s` when present,
plus the final checkpoint. Every available checkpoint must pass; a final RMS
alone cannot hide earlier divergence.

| Field | Comparison | Precommitted gate | Rationale |
|---|---|---:|---|
| Position trajectory | 3-D RMS through horizon `H` | `<= B_rms(H)` | Tight short-horizon detection with the existing 5 cm long-horizon ceiling |
| Position outlier | Maximum per-drone Euclidean error at `H` | `<= B_inf(H)` | Prevents RMS from hiding one drone near a discrete threshold |
| Velocity | Maximum absolute error of each `vx`, `vy`, `vz` component | `<= 0.05 m/s` | Detects controller or physics drift before it is hidden by trajectory aggregation |
| Target | Maximum absolute error of each target component | `<= 0.05 m` | Verifies command and transition propagation as well as motion |
| Roll and pitch | Maximum absolute component error | `<= 0.005 rad` | Witnesses thrust-tilt state without treating attitude as full dynamics |
| Motor state | Maximum absolute error for each normalized motor value | `<= 0.002` | Witnesses motor-lag equivalence |
| Battery | Maximum absolute error | `<= 0.001 percentage points` | Battery is model state surfaced to inspection, not a physical endurance claim |
| `armed` | Per-drone value at every checkpoint | Exact | Discrete state has no numeric tolerance |
| `crashed` | Per-drone value at every checkpoint, plus the threshold-margin rule below | Exact | Crash is irreversible and cascade-sensitive |
| Transition and command lifecycle | Transition phase, command status, failure kind, mission/scenario step and completion tick | Exact | A one-tick difference changes subsequent commands |
| Individual GCS position | Euclidean error | `<= B_inf(H)` | Uses the same state bound rather than a looser display allowance |
| Individual GCS velocity | Per-component absolute error | `<= 0.05 m/s` | Same velocity contract as model state |
| Telemetry centre and average altitude | Absolute component/value error | `<= 0.05 m` | Aggregates should not exceed the long-horizon state ceiling |
| Telemetry average speed | Absolute error | `<= 0.05 m/s` | Same velocity scale as per-drone parity |
| Telemetry swarm radius | Absolute error | `<= 0.10 m` | A radius compares a drone and a derived centre, each with position uncertainty |
| Telemetry average formation error | Absolute error | `<= 0.10 m` | Composes target and position error |
| Telemetry minimum separation | Absolute error when both exactness flags are true | `<= 0.10 m` | Pair distance composes two position errors |
| Telemetry counts and flags | Total/active count, warning-pair count, minimum-separation exactness, and availability flags | Exact, plus the threshold-margin rule below | Discrete telemetry must not be hidden by a float tolerance |
| Telemetry time | Fixed control-tick index and timestamp | Exact | Both paths use the same cadence |

Yaw and health remain unavailable measurements and are excluded from parity
claims. Their placeholder values cannot make the gate pass or fail.

### Threshold-margin rule

Exact byte agreement is necessary but not sufficient for threshold-derived
fields. At horizon `H`, define conservative uncertainty margins from the
precommitted maximum position bound:

```text
M_pair(H) = 2 * B_inf(H) + 0.0001 m
M_sdf(H)  =     B_inf(H) + 0.0001 m
```

The pair margin follows the triangle inequality for two independently
perturbed positions. The SDF margin uses the 1-Lipschitz distance property of
the supported obstacle SDFs. The additional 0.1 mm prevents equality and
rounding at the guard boundary from being accepted.

For the CPU reference state in the same `windows-cuda` test process:

- a pair-crash observation is admissible only when
  `abs(pair_distance - 0.3 m) > M_pair(H)`;
- an obstacle-crash observation is admissible only when
  `abs(obstacle_sdf) > M_sdf(H)`;
- `separation_warning_pairs` is admissible only when every eligible pair is
  outside `[2.0 m - M_pair(H), 2.0 m + M_pair(H)]`;
- `minimum_separation_exact` is admissible only when the true closest eligible
  pair is outside `[8.0 m - M_pair(H), 8.0 m + M_pair(H)]`, matching
  `OperationsMonitor::separation_search_distance`.

A CPU/CUDA discrete mismatch fails immediately even inside a margin. Entering
a margin with equal discrete values is recorded as `threshold_ambiguous`, not
PASS. For crash, the checkpoint that first enters either crash margin and all
later crash-state checkpoints in that trajectory are inadmissible because a
near-boundary difference could irreversibly change the crash set and later
cascade behavior. Such a trajectory cannot support GO.

Dedicated semantic fixtures place cases on both sides of the 0.3 m, 0 m SDF,
2.0 m, and 8.0 m thresholds outside the applicable margins. The crash fixture
also includes the symmetric live/live cascade and wreck/live masking cases.
The N progression uses scenarios whose reference checkpoints remain
margin-safe; any planned run that becomes ambiguous is reported and makes that
acceptance cell NO-GO rather than being silently excluded or rerun with a
post-result tolerance.

A continuously interpreted real collision must pass through the crash margin
on its way to the 0.3 m threshold. Consequently, P3 cannot use a scale run that
actually contains a collision as admissible crash-parity evidence. Crash
semantics are established by the deliberately margin-safe fixtures on both
sides of the thresholds, including cascade masking; scale parity is established
by crash-free, margin-safe runs. The scale runs do not validate collision-event
statistics. This limitation cross-references claim C15 in
`docs/paper-claims.md`: any collision number must still name the 0.3 m legacy
trigger or the separate 0.654 m conservative contact threshold, and P3 does not
make those two counters interchangeable. `docs/evidence/p3-cuda-parity.md` and
the manuscript Limitations section must state this fixture-versus-scale split
explicitly.

### Horizon and early-stop plan

The progression does not run every N for 60 simulated seconds. Planned
horizons and CPU scheduling estimates are fixed before results as follows:

| N | Planned H | Control ticks | Estimated CPU-reference wall time | Execution allowance |
|---:|---:|---:|---:|---:|
| 25 | 60 s | 3,000 | 0.09 s | 0.5 s |
| 100 | 60 s | 3,000 | 0.41 s | 2 s |
| 2,000 | 10 s | 500 | 1.74 s | 10 s |
| 10,000 | 2 s | 100 | 1.99 s | 20 s |

The estimates use the retained P1 MSVC Release end-to-end aggregate means of
0.13635 ms per 20 ms tick at N=100 and 1.64519 ms at N=1,000. The pre-result
scheduling model is `tick_ms(N) = 0.13635 * (N / 100)^1.081561`; wall time is
`tick_ms * H / 0.020 / 1000`. These are workload-planning estimates, not P3
measurements or manuscript performance evidence. The larger allowances account
for P3 obstacle, command, comparison, and artifact work absent from the P1
takeoff smoke. Exceeding an allowance is recorded but does not alter a numeric
parity tolerance.

N=25 and N=100 complete before either large cell. Their measured `B_rms` and
`B_inf` divergence curves versus H are written to immutable raw CSV and a
committed `docs/evidence/p3-divergence-forecast.md` before N=2,000 or N=10,000
runs. With `epsilon = 1e-9 m`, define separately for RMS and maximum error:

```text
q = max over common small-N checkpoints of
    max(0, ln((error_100(H) + epsilon) /
              (error_25(H)  + epsilon)) / ln(4))

forecast(N, H) = (error_100(H) + epsilon) * (N / 100)^q
```

The forecast uses the measured H=10 s checkpoint for N=2,000 and H=2 s
checkpoint for N=10,000. The record also reports every consecutive-checkpoint
growth slope at N=25 and N=100, rather than only the fitted exponent. If either
small-N cell fails, becomes threshold-ambiguous, or if either precommitted
forecast exceeds its corresponding `B_rms(H)` or `B_inf(H)` large-cell bound,
P3 records NO-GO immediately and does not spend the remaining schedule running
large cells. A passing forecast is only permission to run the large cells; it
does not replace their measured gates.

#### Amendment, 2026-08-30: checkpoints where the estimator is undefined

**This paragraph was added after the small cells were measured, and is
therefore a post-hoc change to a precommitted rule.** It was authorised by the
user on 2026-08-30 after the first small-cell run, and is recorded here rather
than applied silently. Evidence:
`docs/evidence/p3-small-cell-acceptance.md`. It must be carried into the
manuscript's Limitations section.

The measured N=25 cell was bit-identical to the strict CPU reference at every
checkpoint, so `error_25(H)` was exactly zero throughout. The exponent then
reduces to `ln((error_100(H) + eps) / eps) / ln 4`, which measures the N=100
divergence against the guard constant instead of against a measured N=25
divergence. Extrapolating that exponent to a 100x agent ratio produced a
forecast of `1.99e5 m`, which is an artefact of fitting a power law through an
exactly-zero point, not a prediction.

The estimator is defined only where both cells actually measured something.
A checkpoint is therefore **informative** only when `error_25(H) > 0` **and**
`error_100(H) > 0`; `q` is estimated over informative checkpoints alone.

- If at least one informative checkpoint exists, the rule above is unchanged,
  including its NO-GO on a forecast that exceeds a large-cell bound.
- If no informative checkpoint exists, the forecast is recorded as
  `not_estimable`. It is **not** replaced by a substitute exponent, a default
  growth assumption, or any other value that would let it read as a pass.

`not_estimable` does not block the large cells, because there is no measured
growth that predicts failure — but it does remove the early-stop protection
the schedule assumed. Two consequences are binding:

1. The large cells are then gated **only** by their own measured `B_rms(H)`
   and `B_inf(H)`, which was always the real evidence.
2. Cells are still run smallest first, so N=2,000 must be clean before
   N=10,000 is attempted. The cheap cell keeps a genuine divergence visible
   early even without a usable forecast.

The manuscript must state that the pre-large forecast could not be estimated,
and why, rather than reporting that a forecast passed.

## 10. Verification and evidence

Implementation follows test-first increments in the required order: common
control facade, controller/cadence, physics, uploads, crashes, GCS adapter,
asynchronous readback, then N = 25, 100, 2,000, and 10,000.

The CPU-only `dev` matrix remains a regression gate, but it supplies no
CPU/CUDA parity number. Every parity number is produced by the
`windows-cuda`-built test or acceptance executable comparing CPU and CUDA
instances initialized in the same process with the same seed, obstacles,
targets, commands, and sampling ticks.

Raw P3 CSV rows include N, seed, scenario, checkpoint tick/time, every measured
continuous divergence and bound, threshold margins and ambiguity status,
discrete mismatch counts, compiler flags, and outcome. The evidence record
`docs/evidence/p3-cuda-parity.md` cites the immutable raw paths, exact command
lines, source commit, hardware/toolchain manifest, all failed or ambiguous
cells, and the final GO/NO-GO decision. Measured divergence is always printed
beside the gate; `pass` without the measured value is not evidence.

Existing CPU golden tests, seed-42 initialization tests, allocation probes,
and renderer zero-copy tests remain unchanged and must pass. Renderer packers,
shaders, assets, and R0-R11 presentation behavior are outside P3.
