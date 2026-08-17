# Native renderer R8 design

## Scope and constraints

R8 adds the runtime command layer, target resolution, groups, command history,
live pause/speed controls, and the first Ground Control Station shell. Commands
remain control-layer operations: UI code may enqueue intent but never writes
positions, velocities, transforms, or `SwarmState` directly. The tactical map,
mission planner, telemetry aggregation, persistent event recording, and network
acknowledgement states remain R9/R10 work.

R8 command execution is supported by the authoritative CPU `Simulation` path.
The current CUDA live path owns a benchmark-oriented `ISwarmBackend` whose
kernels use one global target and do not implement `Simulation` formations,
obstacles, arming, health, or transition gates. Extending it would require a
second command/formation engine and device-side completion reductions. That is
outside this phase and would create false parity. On CUDA, the GCS remains
available for inspection, selection, groups, history, pause, and simulation
speed, but state-changing swarm controls are disabled with an explicit
"CPU backend required" message. The README and UI state this boundary.

## Command model and lifecycle

The GL-free command model lives under `src/control`. `CommandType` covers
takeoff, land, hold, move, altitude, speed, the seven existing formations, and
return-home. A command record contains a monotonic ID, issue/start/finish
simulation times, target description, parameters, affected count, status, and
failure text. Status is exactly `queued -> executing -> completed | failed`;
there are no synthetic transport states.

Targets are `all`, `group`, `selection`, or `single`. Target resolution occurs
when the operator issues the command. The command stores a sorted, unique
snapshot of drone indices and a human-readable target label, so later group or
selection edits cannot silently retarget queued work. Indices are the only
drone identity; simulation state is never copied into a group.

The queue executes one command at a time. This matches `ScenarioRunner`'s
existing completion-gated state machine, avoids conflicting writes for
overlapping groups, and permits one active formation transition. Queue/history
storage is bounded: at most 64 pending commands and 256 total records. When the
history is full, only terminal records may be evicted; otherwise issue fails
cleanly instead of losing an active command.

Completion logic is extracted from `ScenarioRunner` into a shared GL-free gate
function. Altitude, target-distance, transition, and immediate gates operate on
either all drones or an index span, skip crashed drones, honor armed inclusion,
and fail commands that resolve to no active drones. Each command has settle and
timeout values; timeout produces `failed`, never a false completion.

## Subset control inside Simulation

Legacy whole-swarm APIs stay source-compatible and preserve their loop order
and arithmetic for golden traces. New indexed overloads are used by R8.

The single global control assumptions are replaced for subset work as follows:

- cruise altitude and speed limit become per-drone buffers;
- home coordinates are captured per drone during reset;
- move/hold/altitude/takeoff/land/return-home update only indexed targets;
- formation centers are computed from the targeted cohort's current targets;
- formation slot assignment and transition arrays map local cohort slots back
  to global drone indices;
- the active transition owns a sorted snapshot of its cohort and its phase and
  layer altitudes. Because the runtime queue is serialized, one active
  transition is sufficient and overlapping groups cannot race.

`set speed` limits controller output per targeted drone while the physics
engine retains its existing global safety clamp. Default per-drone limits equal
the existing configuration limits, so a session that issues no commands uses
the same calculations and produces bit-identical traces. `hold` copies current
positions into targets; `return home` targets the reset-time home XY at the
cohort's current cruise altitude. Neither operation writes position or
velocity.

Formation construction is generalized over a sorted index span. Full-swarm
wrappers use the same ordered indices and preserve existing slot construction,
Hungarian assignment, and transition sequencing. Allocation remains on the
cold command path; `Simulation::step` remains allocation-free.

## Groups and single selection owner

`GroupRegistry` owns bounded group metadata: monotonic ID, unique non-empty
name, RGBA color, and a sorted unique vector of indices. It supports create,
rename, delete, assign, unassign, membership lookup, and trimming after swarm
size changes. Deleting a group never deletes or mutates drones. Membership may
overlap; serialization of command execution defines conflict behavior.

`SelectionState` remains the sole selection owner in `view_main`. The GCS,
existing drone list/detail panel, and 3D marker all borrow it. Selecting a group
calls `SelectionState::set(group.indices())`; no panel keeps a shadow selection.

## LiveSource boundary

`LiveSource` owns the command center because it already owns the private CPU
`Simulation`. It exposes narrow operations for group management, target
selection, command issue, and read-only history. Its `advance` ticks the command
state machine alongside simulation steps. CUDA reports commands unavailable
rather than pretending to execute them.

Live pause and speed are backend-independent. Pause discards wall-clock delta
so resume cannot trigger catch-up; speed scales incoming wall time within the
same bounded accumulator. These global simulation controls are not commands and
are shown separately from target-bearing swarm controls.

## GCS shell and layout

`G` toggles a left-rail Ground Control Station window. `--gcs on|off` provides
scripted acceptance control. The window uses tabs for OVERVIEW, SWARM, DRONES,
MISSION, TELEMETRY, and EVENTS; TELEMETRY and EVENTS are labeled R10 stubs.
The active target banner is repeated immediately above every state-changing
command cluster, including the extended Drone Detail controls.

When the GCS is visible, the responsive GL-free layout divides the existing
left rail between the GCS and the collapsed-by-default Environment Editor.
When closed, the editor regains the full rail. The overlay never resizes the GL
viewport, and default rectangles remain disjoint at the R6 resolution/DPI
matrix. Lists use ImGui clipping, command history is bounded, and formatted
summary data is cached where necessary to protect the 2,000-drone frame tail.

The Drone Detail panel adds altitude, scalar speed, heading, group membership,
and a single-drone target banner plus command controls. It retains Focus,
Follow, armed/crashed state, and the existing live/replay battery caveat.

## Verification and commits

GL-free `[r8]` tests cover group lifecycle and targeting, target snapshots,
queue ordering and every status transition, bounded history, timeout/failure,
subset target writes, formation isolation, hold/speed/home behavior, selection
synchronization, live pause/speed, and layout non-overlap. Golden traces and the
allocation suite must remain green.

`scripts/r8_acceptance.ps1` runs `[r8]`, greps UI sources for prohibited state
writes, starts a real CPU OpenGL command smoke, captures the GCS, and profiles a
2,000-drone CUDA viewer with `--gcs on` against the committed R7 2x baseline.
Implementation is split into buildable commits for the control/simulation core,
LiveSource integration, GCS UI, and acceptance evidence.
