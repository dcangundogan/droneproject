# Native renderer R9 design

## Scope and invariants

R9 adds a tactical map and operator-authored waypoint missions on top of the
R8 command layer. It does not add a second simulation state, a second command
executor, or any direct position/velocity writes. The map borrows the current
`FrameView` on CPU/replay and the existing `DeviceSwarmView` on CUDA. Missions
compile to ordinary R8 commands and therefore inherit target snapshots,
serialization, completion gates, failure handling, and bounded history.

The map uses simulation/world coordinates directly: x is horizontal, y is
vertical in the map, and z is altitude. Its initial bounds are the active
environment terrain square. Pan and zoom only change a two-dimensional view
transform; they never modify the 3D `Camera`.

## Mission model and execution

The GL-free mission model lives under `src/control`. A `MissionWaypoint`
contains x, y, altitude, and target speed. `MissionPlan` owns a bounded vector
of waypoints and supports append, remove, edit, and stable reorder operations.
Invalid non-finite coordinates, non-positive altitude/speed, and plans above
the fixed waypoint limit are rejected before they can reach the command queue.

Executing a mission compiles every waypoint to two existing `CommandRequest`s:
an immediate `set_speed`, followed by a completion-gated `move_to`. The whole
sequence is submitted atomically through `CommandCenter::issue_sequence`.
Capacity and target resolution are validated before any records are appended,
so a long plan cannot leave a partially queued mission. Each request resolves
its target at submission time and stores the same immutable sorted index
snapshot used by R8. The existing serial queue then guarantees that waypoint
N+1 cannot start until waypoint N's move gate completes or fails.

No new mission lifecycle shadows command history. The planner displays the
IDs/statuses of the generated R8 commands, and command failure naturally stops
progress behind that command until the queue advances according to the R8
executor.

## Tactical-map rendering and CUDA boundary

The OpenGL map renderer owns one framebuffer with color and R32UI pick
attachments and one marker instance buffer. A single instanced `GL_POINTS`
draw renders all drone markers. A second pass uses the same instances and
`gl_VertexID`/instance identity to write drone index + 1 into the pick target;
selection reads one integer pixel only when the operator clicks. Obstacles,
world bounds, planned paths, and waypoint symbols are small batched line/point
buffers, not per-drone ImGui widgets or draw calls.

CPU live and replay paths stream x/y directly from the borrowed `FrameView`
into persistently sized marker storage. CUDA live mode registers the marker
buffer with CUDA and launches one packing kernel from `DeviceSwarmView` into
the mapped OpenGL buffer. No full swarm state crosses to the host, and the map
keeps no synchronized position copy. Group colours are an index-colour table
derived from bounded group metadata and uploaded only when group membership
changes; selection is drawn as a batched overlay from the shared
`SelectionState`.

Map positions refresh at a fixed 8 Hz operator-display cadence. Pan, zoom,
selection, and waypoint editing remain frame-rate responsive. On CUDA, the map
buffer joins the existing CUDA--OpenGL mapping only when a refresh is due; on
other frames the last device-resident positions are reused. This avoids a
per-frame dependency between the late UI draw and the next simulation/render
pack while remaining
visibly live and device-resident.

Map framebuffer/buffer growth occurs only when the panel or swarm capacity
grows. Normal per-frame update and draw paths allocate nothing. The GL-free
map transform exposes world/screen conversion, clampable pan/zoom, and nearest
waypoint editing seams for tests.

## UI and input ownership

The existing GCS MISSION section becomes the tactical-map/planner workspace.
It reuses the R8 target picker and repeats the active-target banner next to
`EXECUTE MISSION`. A click selects the picked drone through the one shared
`SelectionState`; group legend controls select through the same owner. In add
mode, a map click converts to world x/y and appends a waypoint with the current
altitude/speed defaults. The table supports edit, remove, and up/down reorder.

The map canvas is an ImGui item. Hovered wheel and drag gestures are consumed
inside the GCS, causing `WantCaptureMouse` to remain true when the R6 camera
input frame is built later in `Hud::draw`. This keeps map pan/zoom/clicks from
orbiting, panning, or zooming the 3D camera. Scripted camera modes retain their
existing guards.

## Verification and delivery

GL-free `[r9]` tests cover waypoint validation and CRUD, stable reorder,
world/screen round trips, zoom anchoring, atomic mission submission, immutable
selection/group snapshots, and end-to-end gate sequencing without teleporting.
The allocation probe covers steady-state map geometry preparation. The R9
acceptance script runs tagged tests, guards UI/map sources against direct state
writes, captures a CPU mission/map screenshot, profiles a 2,000-drone CUDA map
against the committed R8 baseline, and enforces the 10% frame-p99 limit.
