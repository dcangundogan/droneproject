# Prompt — Ground Control Station, renderer UX, and visual quality (R6–R11)

> Companion to `docs/cpp-port-prompt.md` and `docs/cpp-renderer-prompt.md`.
> Paste this whole file as the opening message of a fresh session. Those two
> prompts describe the engine and renderer that already exist; this one
> describes the six phases that come after R5.
>
> **Do not start all six phases.** Read the whole file, then execute one phase
> at a time in the order given. Each phase ends with a green build, green
> tests, an acceptance script, and a commit.

---

## Mission

The simulator, the native renderer, and the environment editor all work. What
is missing is everything an *operator* touches:

1. **The camera cannot be moved.** `Camera::orbit/zoom/pan` are implemented,
   clamped, and unit-tested — and never called by anything.
2. **There is no anti-aliasing and no mip filtering**, so a swarm of thousands
   of small moving drones shimmers and the terrain visibly tiles.
3. **There is no way to command the swarm at runtime.** `Simulation` has a full
   verb set (`takeoff`, `land`, `set_waypoint`, seven formations), but
   `LiveSource` — the only thing the renderer talks to — exposes none of it.

The goal of R6–R11 is a Ground Control Station: a professional graphical
control interface for large swarms, built on top of the command layer that
already exists rather than beside it.

---

## Ground rule: this codebase already does most of what you might be tempted to build

Before planning anything, read this table. Several features that look missing
are already implemented and must be **reused, extended, and refactored — not
rewritten**. Rewriting any row below is a failure of the phase.

| You might think you need to build… | It already exists |
|---|---|
| Drone-list virtualization for 10k drones | `ImGuiListClipper` at `src/render/hud.cpp:202` |
| A drone ID search/filter | `parse_drone_filter`, `hud.cpp:165`; input at `hud.cpp:191` |
| Drone selection and a detail panel | `hud.cpp:177-249`; selection state at `hud.hpp:37-39` |
| Camera-follow for a drone | `hud.cpp:233,236` → `Camera::focus` |
| A drone LOD / culling system | `DronePacker`, `src/render/drone_lod.hpp` — three distance bins, frustum culling, L0 count cap |
| GPU instance packing for the swarm | `src/render/cuda/instance_packer.cu`, zero-copy CUDA–GL interop |
| A render settings panel | `draw_render_settings`, `hud.cpp:114` |
| Swarm command verbs | `Simulation::takeoff/land/set_waypoint/formation_*/reset`, `src/sim/simulation.hpp` |
| Per-drone target state | `SwarmState::target_x/target_y/target_z`, `src/core/state.hpp` |
| A mission/command executor with completion gating | `ScenarioRunner`, `src/app/scenario.hpp` — `Action`, `Gate`, `Phase`, per-step timeout/tolerance/dwell |
| Battery and health telemetry | `SwarmState::battery/health`; drained in `src/sim/physics.cpp:131` |
| A neighbour structure for separation metrics | `SpatialGridCpu`, `src/sim/spatial_grid.hpp` |
| Obstacle GPU picking | `Renderer::pick_obstacle` → R32UI ID buffer, `src/render/obstacle_renderer.cpp` |
| A per-stage CPU/GPU profiler with p99 and CSV export | `src/render/profiler.hpp` |
| An allocation probe for hot paths | `tests/support/allocation_probe.hpp`, used by `tests/test_step_allocations.cpp` |
| Golden-trace regression protection | `tests/test_golden_trace.cpp` against `tests/data/*.bin` |

---

## Working agreement

The repo works in numbered phases. Match the pattern exactly:

1. **Inspect first.** Read the files named in the phase before proposing
   anything. Report a concise plan: files you will touch, new components you
   will introduce, and the design decisions the phase calls out. Wait for
   approval before implementing.
2. **Design note** at `docs/superpowers/specs/<date>-native-renderer-r<N>-design.md`
   for any phase that introduces new architecture (R6, R8, R9).
3. **Incremental commits.** No one-shot rewrites. The project must build and
   `drone-view` must run after every commit.
4. **Tests tagged `[rN]`** in `tests/`. Follow the existing convention of
   keeping logic GL-free and unit-testable behind a seam — see
   `tests/test_camera.cpp`, `tests/test_drone_lod.cpp`, and
   `tests/test_environment_editor.cpp`, none of which need a window.
5. **`scripts/r<N>_acceptance.ps1`** modelled on `scripts/r5_acceptance.ps1`:
   run `swarm_tests "[rN]"`, then a real-OpenGL smoke via `drone-view`, then
   print a PASS summary of what was proven.
6. **Evidence, not assertions.** Every performance and visual claim needs a
   captured artefact: a profiler CSV, a screenshot pair at identical camera
   state, or test output. Capture the baseline *before* you change anything.

### Commit style

Match the existing log: `feat(render):`, `fix(sim):`, `test(gcs):`,
`docs:`. Present tense, lower case after the colon.

---

## Global constraints — all phases

**Simulation integrity.**
- Golden traces must stay bit-identical. `tests/test_golden_trace.cpp` against
  `tests/data/*.bin` enforces this and must stay green in every phase.
- Rendering-only features — selection outlines, camera follow, map icons, UI
  highlights — must never write to `SwarmState`.
- No teleporting. A command sets *targets*; the existing controller and physics
  decide how drones get there. `Simulation::set_waypoint`
  (`src/sim/simulation.cpp:115`) is the model to follow: it computes per-drone
  offsets from the swarm centroid and writes `target_x/y/z`, then lets the
  controller fly them.
- Do not change obstacle positions, collision volumes, coordinate conventions,
  or physics constants to make the UI easier.

**Determinism.**
- `--camera path-orbit` and `--camera fixed` must remain a pure function of
  frame index. Interactive input must have zero effect in those modes; the
  existing `if (mode_ != CameraMode::orbit) return;` guards in `camera.cpp`
  are what protect this. Add a test.
- Scripted runs (`--frames N`, `--screenshot`, `--profile`,
  `--switch-environment`) must keep working unchanged.

**Performance.**
- Target: 2,000+ drones interactive, 10,000 drones at the R2 budget.
- No per-frame heap allocation on the render, input, HUD, or GCS paths. Reuse
  `tests/support/allocation_probe.hpp`.
- No per-drone UI widget, no per-drone draw call, no per-frame rebuild of any
  list or buffer.
- Every phase reports frame-stage p99 from a `--camera path-orbit --frames 600`
  profiler run at 2,000 drones, against the previous phase's baseline. The
  allowed regression is stated per phase.

**No fabrication.**
- Only surface telemetry that exists. Real per-drone state is: position,
  velocity, roll/pitch/yaw, four motor values, target position, battery,
  health, armed, crashed (`src/core/state.hpp`).
- There is **no** GPS state, no link quality, no comms model, no per-drone
  failure model beyond `crashed`. Do not invent them.
- Battery/health are real in live CPU mode and **fabricated in replay** —
  `hud.cpp:228` hardcodes `1.0F, 1.0F`. Either show them only when live, or
  mark them explicitly unavailable in replay.

---

# R6 — Interactive camera, input priority, and the HUD shell

**Why first:** every later phase depends on a correct input-priority model and
a single shared selection state. Build them once, here.

## What exists

`Camera` (`src/render/camera.hpp`, `camera.cpp`) implements `orbit()`,
`zoom()`, `pan()`, `focus()`, with elevation clamped to ±89° and radius to
[2, 1200]. All four early-return unless `mode_ == CameraMode::orbit`.

**Nothing calls them.** The only call site is `renderer.cpp:311`
(`camera.update`). `src/render/window.cpp` registers no GLFW input callbacks —
`Window::poll()` is `glfwPollEvents()` and nothing more.

## Scope

### Camera input

Wire mouse and keyboard to the existing methods. Do not change the camera's
math, clamps, or mode semantics.

- Left-drag → `orbit()`
- Middle-drag or Shift+left-drag → `pan()`
- Scroll → `zoom()`
- `F` focuses the selected drone, `R` resets to the default orbit pose

**Input priority.** ImGui wins. Camera input is ignored whenever
`ImGuiIO::WantCaptureMouse` (mouse) or `WantCaptureKeyboard` (keyboard) is set,
and while a gizmo is active. `hud.cpp:426` already does exactly this check for
editor picking — match it.

**Callback-ordering hazard — get this right.** `Hud`'s constructor calls
`ImGui_ImplGlfw_InitForOpenGL(window.handle(), true)` (`hud.cpp:476`) with
`install_callbacks = true`, which captures whatever GLFW callbacks exist *at
that moment* and chains to them. Installing camera callbacks after `Hud` is
constructed silently breaks ImGui input. Either install yours before `Hud` is
constructed in `src/app/view_main.cpp`, or drive the camera from `ImGuiIO`
state inside the frame loop. State which you chose and why.

`Camera::zoom()` is linear (`radius_ - scroll_ticks`), so one tick moves the
same absolute distance at radius 2 and at radius 1200. Making it proportional
is in scope; if you do, update `tests/test_camera.cpp` (the clamp assertions
must still hold) and call the change out explicitly.

### Selection as shared state

Selection currently lives in `Hud` (`hud.hpp:37-39`). R8–R10 need the same
selection visible to the GCS, the tactical map, and the 3D scene. Extract it
now into one owner — a small `SelectionState` holding the selected drone set —
and have every consumer observe it. **One authoritative selection, no copies.**

Design it for multi-selection from the start (R8 needs it), even if R6 only
ever populates one element.

### Drone list and inspector completion

Build on the existing panel; do not replace the clipper or the filter.

- Double-click a row, or a **Focus** button, focuses the camera on that drone.
- Arrow keys / PageUp / PageDown navigate. `ImGuiConfigFlags_NavEnableKeyboard`
  is already set (`hud.cpp:472`) — check what nav gives you for free first.
- The selected row is visibly highlighted.
- `Escape` collapses the drone panel and must not close the app.
- Fix the battery display bug: `SwarmState::battery` is 0–100
  (`physics.cpp:33,131`) but `hud.cpp:243` prints `battery * 100.0F`, showing
  "10000.0%" in live mode. Pick one convention and apply it in both
  `DroneTelemetry` and the HUD.

### HUD shell

- `F3` toggles the Performance HUD overlay (`hud.cpp:517`), default on.
- `F1` toggles a controls/help overlay.
- Panels must not overlap. Today "Performance HUD" is pinned top-left
  (`hud.cpp:509`) and "Render Settings" top-right (`hud.cpp:104`) with
  `ImGuiCond_Always`, while "Drones", "Drone Detail", and "Environment Editor"
  float freely. Give every panel a deliberate default position and size, and
  stop forcing position every frame where the operator should be able to move
  the window. This layout must still have room for the GCS in R8.
- DPI scaling via `ImGuiStyle::ScaleAllSizes` and a scaled font from the GLFW
  content scale. **Careful:** editor picking converts mouse position with
  `io.DisplayFramebufferScale` (`hud.cpp:428-431`) and `Window::width()/height()`
  return framebuffer pixels. Do not break that — verify it in acceptance.

## Non-goals

No shaders, materials, terrain, anti-aliasing, LOD changes, 3D selection
marker, or command layer. Those are R7 and R8.

## Acceptance

- Drag orbits, scroll zooms, drag-pan works; none of it fires while the cursor
  is over an ImGui panel or while a gizmo is being dragged.
- Scrolling the drone list scrolls the list and does not zoom the camera.
- 10,000 drones: filtering and selecting stay responsive; the clipper still
  limits work to visible rows.
- Double-click or Focus centres the camera; follow tracks the drone.
- `Escape` collapses the drone panel; `F3` and `F1` toggle their overlays.
- No overlap at 1280×720, 1600×900, 3840×2160, and at 150% and 200% DPI.
  Obstacle picking still hits the correct obstacle at non-100% DPI.
- Interactive input has zero effect in `path-orbit` and `fixed` camera modes
  (tested).
- `swarm_tests` fully green including `[r0]`–`[r5]`.
- Frame-stage p99 within **5%** of the pre-change baseline at 2,000 drones.

---

# R7 — Anti-aliasing, texture filtering, shadows, selection marker

**Why now:** the GCS is unusable if the operator cannot visually track the
drone they selected, and the shimmering is worst exactly at swarm scale.

## What exists — and the diagnosis

- **No anti-aliasing anywhere.** No `GLFW_SAMPLES` hint in `window.cpp`, no
  `glEnable(GL_MULTISAMPLE)`, no post-process AA pass. There is no existing AA
  setting to expose; it must be built.
- **Terrain has one mip level and no anisotropy.** `terrain.cpp:302` calls
  `glTextureStorage2D(texture, 1, ...)`; lines 305–306 set `GL_LINEAR` min/mag.
  Albedo tiles at `albedo_repeat = 90` (`terrain.cpp:332`). Single-mip plus a
  high repeat is the direct cause of both the shimmer and the visible tiling.
- **Shadow map is point-sampled.** `drone_renderer.cpp:449-455` uses
  `GL_NEAREST` with `GL_TEXTURE_COMPARE_MODE`; no PCF.
- **Far drones are point-size billboards** (`drone_renderer.cpp:653`,
  `GL_PROGRAM_POINT_SIZE`) with no minimum screen footprint, so they flicker
  between pixels.
- **Selection has no 3D representation** at all.

## Scope

1. **Anti-aliasing.** MSAA via `glfwWindowHint(GLFW_SAMPLES, n)` +
   `glEnable(GL_MULTISAMPLE)`, or a post FXAA pass if MSAA conflicts with the
   pipeline. Justify the choice. Expose off/2×/4×/8× in Render Settings and as
   `--msaa` in `src/app/view_options.hpp`. **`Window::save_screenshot` reads
   `GL_FRONT` directly** (`window.cpp:87`) — verify scripted PNG readback still
   works with a multisampled default framebuffer.
2. **Terrain filtering.** Full mip chain plus anisotropic filtering where
   `GL_EXT_texture_filter_anisotropic` is available, with a clean fallback.
   Reduce tiling with shader-side detail/macro variation, not by lowering
   `albedo_repeat` alone.
3. **Shadows.** `GL_LINEAR` plus a small PCF kernel on the comparison sampler.
   Handle acne and peter-panning with the existing `GL_POLYGON_OFFSET_FILL`
   path (`drone_renderer.cpp:543`), not a new mechanism.
4. **Far-drone stability.** Give L2 billboards a stable minimum screen
   footprint. **Swarm density must stay readable — do not cull more
   aggressively and do not hide part of the swarm.**
5. **Selection marker.** A ring or outline around selected drones, as one extra
   instanced draw — not a per-drone pass, not a per-drone label. It reads from
   the R6 `SelectionState` and must not touch `SwarmState` or the drone's own
   instance data. This is what makes R8's group highlighting possible.

## Non-goals

Building materials, atmosphere, horizon, and terrain art direction are R11. Do
not touch the LOD classification thresholds or the CUDA packer.

## Acceptance

- Before/after screenshots at identical camera state via
  `--camera path-orbit --frames N --screenshot`.
- Distant-drone shimmer visibly reduced at 2,000 drones; density still readable.
- A selected drone is findable in a 2,000-drone swarm within a couple of
  seconds.
- Every new setting defaults to the previous behaviour in scripted mode, so
  R0–R6 acceptance runs stay comparable.
- Frame p99 within **10%** of the R6 baseline at the default AA level; report
  the measured cost of each AA level separately.

---

# R8 — Command layer, control targets, and groups

**This is the core of the GCS.** Everything after it is presentation.

## What exists — read this before designing anything

`Simulation` (`src/sim/simulation.hpp`) already exposes the verb set:
`takeoff(altitude)`, `land()`, `set_waypoint(x, y, z)`, `formation_grid`,
`formation_circle`, `formation_v`, `formation_column`, `formation_arrow`,
`formation_helix`, `formation_rings`, `reset()`.

`ScenarioRunner` (`src/app/scenario.hpp`) is **already a command executor with
completion gating**: an `Action` enum matching those verbs, a `Gate` enum
(`altitude`, `targets`, `transition`) that defines when a step is done, a
`Phase` state machine (`idle`, `pending`, `running`, `dwell`), and per-step
tolerance, settle time, dwell, and timeout. The QUEUED / EXECUTING / COMPLETED
/ FAILED lifecycle the GCS needs is a generalization of this, not a new system.

`SwarmState` (`src/core/state.hpp`) already stores **per-drone**
`target_x/target_y/target_z`, and `Simulation::set_waypoint`
(`simulation.cpp:115`) already writes them per drone from a swarm centroid.

### The three real problems

**(a) Every verb is whole-swarm.** `formation_center_x_/y_/z_`, `offset_x/y/z_`,
`cruise_altitude_`, and `transition_phase_` are single global values on
`Simulation`. Commanding a *subset* means these become per-group. This is the
central design problem of the phase — solve it explicitly in the design note.

**(b) `LiveSource` has no command surface.** `src/render/live/source.hpp`
exposes only `set_obstacles` and `set_default_altitude`; it owns `Simulation`
privately. The GCS talks to `LiveSource`, so the command path has to be opened
here.

**(c) The CUDA path bypasses `Simulation` entirely.** `ISwarmBackend`
(`src/core/backend.hpp:56`) offers only `reset`, `build_neighbors`,
`compute_control`, `integrate`, `read_state`. In `LiveSource`
(`live/source.cpp:19-26`), a CUDA backend leaves `simulation_` null. **Decide
and state up front:** either GCS commands are CPU-path-only for this phase
(acceptable — say so in the UI and the README), or `ISwarmBackend` gains a
target-writing surface. Do not discover this halfway through.

## Scope

### Command representation

Generalize `ScenarioRunner` into a runtime command queue. A command carries:
id, issue timestamp (simulation time), target, type, parameters, and status.
Status lifecycle is `QUEUED → EXECUTING → COMPLETED | FAILED`. **Do not
simulate SENT or ACKNOWLEDGED** — there is no transport. Keep the type open so
a transport could add them later.

Completion comes from the existing gate logic, not from a timer.

Bounded storage: a ring buffer for history, sized so a long session cannot grow
without limit.

### Control targets

A command targets one of: all drones, a group, the current selection, or a
single drone. The active target must be visible next to every state-changing
control — it must never be ambiguous whether an action hits one drone or two
thousand.

Targets reference drones **by index only**. No duplication of simulation state.

### Groups

Create, rename, delete (without deleting drones), assign, unassign, select a
whole group, command a whole group. A group is a set of indices plus a name and
a colour, nothing more.

### Commands to expose

Only what `Simulation` supports or what you implement properly through it:
take off, land, hold position, move to, set altitude, set speed, change
formation (grid, circle, V, column, arrow, helix, rings), return home.

"Hold position" and "set speed" may not exist yet — if so, add them to
`Simulation` as real control-layer operations that write targets and let the
controller fly them. Never write positions or velocities directly.

### GCS shell

`G` toggles the Ground Control Station. Sections: OVERVIEW, SWARM, DRONES,
MISSION, TELEMETRY, EVENTS — the last two may be stubs until R10.

It must open and close without permanently shrinking the 3D viewport, coexist
with the R6 panel layout without overlap, scale across resolution and DPI, and
read from the R6 `SelectionState` so that selecting a drone in the GCS selects
it in the drone list and in the 3D scene, and vice versa.

Visual language: compact controls, high information density, dark translucent
panels, subtle borders, clear status indicators. An engineering console, not a
game HUD. The 3D scene stays the primary element.

### Individual drone control

Extend the existing Drone Detail panel rather than adding a second one. Show
only real state — position, altitude, speed, heading from `yaw`, group
membership, armed/crashed, and battery/health *with the R6 fix and the replay
caveat*. Add Focus, Follow, and the per-drone command set.

### Live simulation control

`LiveSource::advance` has no pause. Add pause/resume and a simulation-speed
control for live mode, mirroring what `ReplaySource` already offers for replay.
Keep global simulation controls **visually separated** from swarm commands.

## Non-goals

Tactical map and mission planner are R9. Telemetry aggregation and events are
R10.

## Acceptance

- Operator can target all / a group / the selection / one drone, and the active
  target is always visible before execution.
- Groups can be created, renamed, deleted, populated, selected, and commanded.
- Every command routes UI → command queue → `Simulation`/controller. **Grep the
  diff: there must be no assignment to a drone position, velocity, or transform
  from any UI code path.**
- Selection is synchronized between GCS, drone list, and 3D scene, with exactly
  one owner.
- Command history shows what was issued, to whom, and its status, with bounded
  storage.
- Golden traces bit-identical; a session that issues no commands produces
  numerically identical results to R7.
- 2,000 drones with the GCS open: frame p99 within **10%** of the R7 baseline.
- Tests `[r8]` cover the command lifecycle and group targeting **GL-free**, the
  way `tests/test_environment_editor.cpp` covers the editor.

---

# R9 — Tactical map and mission planner

## Scope

### Tactical map

A 2D top-down view in the simulation's own coordinate system (see
`src/render/coords.hpp` — world is z-up) showing simulation bounds, obstacles,
drone positions, selection, groups, waypoints, and planned paths.

**It reads live simulation state. It must not keep a synchronized copy.**

Thousands of drones means batching or instancing — one draw for all drone
markers, not one widget or one draw call per drone. Render it into a texture or
via a batched draw list; do not create ImGui items per drone.

Interaction: pan, zoom, select a drone, select a group, place a waypoint. Map
interaction must not reach the 3D camera — reuse the R6 input-priority model.

### Mission planner

A waypoint mission for a single drone, the selection, or a group. Each waypoint
carries position, altitude, and target speed. Waypoints can be added, removed,
reordered, edited, and — if practical — dragged on the map.

`EXECUTE MISSION` submits the mission through the R8 command queue as a
sequence of gated commands. This is precisely what `ScenarioRunner` already
does for scripted scenarios; the mission executor should be the same machinery
driven by operator-authored steps instead of `build()`.

**Do not teleport between waypoints.** Each waypoint sets targets; the existing
controller flies them; the gate decides arrival.

## Acceptance

- The map reflects live positions with no separate copy of drone state.
- 2,000 drones on the map: frame p99 within **10%** of the R8 baseline, and no
  per-frame allocation on the map path.
- A multi-waypoint mission on a group executes end to end, drones fly rather
  than jump, and each waypoint completes via its gate.
- Map interaction never moves the 3D camera.
- Tests `[r9]` cover mission construction and step sequencing GL-free.

---

# R10 — Telemetry, events, and command recording

## Scope

### Telemetry dashboard

Only metrics the model actually supports: active and total drone count, average
altitude, average speed, swarm centre, swarm radius, minimum inter-drone
separation, formation error (distance from each drone to its `target_*`),
separation warnings.

**Use `SpatialGridCpu` (`src/sim/spatial_grid.hpp`) for minimum separation** —
it is what `detect_crashes` already uses. Never do an O(N²) sweep.

Aggregates update at a fixed lower rate (a few Hz), not per rendered frame, and
into a preallocated buffer. Add the aggregation as its own profiler stage so
its cost is visible in the CSV.

### Events

Real event sources only: crash detection (`crashed` flag), transition-phase
changes (`Simulation::transition_phase()`), gate completion from R8, command
failure and timeout, separation-threshold violations.

Each event carries a simulation timestamp and the drone or group id. Clicking a
drone event selects that drone and offers Focus.

**Rate-limit and aggregate.** A 2,000-drone separation violation must produce
one aggregated event, not 2,000 rows. Bounded storage, same as command history.

### Command recording for replay

If — and only if — it fits the existing architecture: record issued commands
with their simulation timestamps so an operator-driven session can be
reproduced. `src/net/frame_recorder.hpp` and the protocol-v1 JSONL format are
the integration points.

**Weigh this carefully before starting.** `ProtocolDecoder`
(`src/net/protocol.cpp`) has three separate hardening commits against UB on
malformed input. If extending the wire format risks that work, record commands
to a **separate sidecar file** instead and say so. Existing replays must keep
loading unchanged either way.

## Acceptance

- Every displayed metric traces to real state; nothing invented.
- Telemetry aggregation appears as its own profiler stage and costs less than
  1 ms per update at 2,000 drones.
- A mass separation violation produces a bounded, aggregated event stream.
- All existing replay files still load and play identically.
- Frame p99 within **5%** of the R9 baseline.

---

# R11 — Terrain, building, and atmosphere art pass

Deliberately last: the most subjective phase and the hardest to verify. It may
be deferred indefinitely without blocking the GCS.

## Scope

1. **Terrain material** — colour and roughness variation, slope- and
   height-based blending, better contact where buildings meet ground.
   `terrain_height_at()` results and collision geometry must not change.
2. **Buildings** — materials, window appearance, roof detail, per-instance
   variation via `src/render/obstacle_renderer.cpp`. **Dimensions, positions,
   bounding volumes, and collision behaviour must not change**;
   `tests/test_obstacle_transform.cpp` and `tests/test_obstacles.cpp` guard it.
3. **Atmosphere** — distance fog / aerial perspective, improved ambient, a more
   natural horizon so the terrain's rectangular edge is less obvious. Do not
   hide the edge by shrinking the simulated area.
4. Optionally extend `src/render/sky.cpp` with prefiltered specular IBL — the
   comment at `sky.cpp:194` marks this as the intended extension point.
5. Fold R7 and R11 settings into a single quality preset
   (low / medium / high / ultra) in Render Settings.

## Acceptance

- The low preset reproduces R7 output exactly, so earlier acceptance runs stay
  reproducible.
- High preset at 2,000 drones: frame p99 within **15%** of the R10 baseline.
- No change to simulation results, obstacle placement, or collision volumes.

---

## Phase order and dependencies

```
R6  input, camera, selection state, HUD shell
 └─ R7  AA, filtering, shadows, selection marker
     └─ R8  command layer, targets, groups, GCS shell     ← the GCS proper
         └─ R9   tactical map, mission planner
             └─ R10  telemetry, events, command recording
                 └─ R11  art pass (deferrable)
```

R6 and R7 are prerequisites, not optional polish: R8's group highlighting needs
R7's selection marker, and every GCS panel needs R6's input-priority model and
single selection owner.

---

## Start here

Read `src/render/hud.cpp`, `src/render/camera.cpp`, `src/render/window.cpp`,
`src/app/view_main.cpp`, `src/sim/simulation.hpp`, `src/app/scenario.hpp`,
`src/render/live/source.hpp`, and `src/core/backend.hpp`. Then report your R6
plan — files to touch, your input-priority design, and your callback-ordering
decision — and wait for approval before writing code.
