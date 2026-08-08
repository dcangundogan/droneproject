# Native renderer R6 design

## Scope

R6 connects the existing orbit camera to operator input, extracts selection
from the HUD into shared state, completes the drone list/detail workflow, and
gives the HUD a DPI-aware default layout. It does not change simulation state,
rendering quality, LOD, shaders, or command behavior.

## Input ownership and ordering

Camera input is sampled from `ImGuiIO` inside `Hud::draw`, after the ImGui frame
and widgets have been built. The resulting camera change is visible on the next
rendered frame. This deliberately avoids installing GLFW callbacks:
`ImGui_ImplGlfw_InitForOpenGL(..., true)` remains the only callback installer,
so its callback chaining cannot be invalidated by construction order.

`CameraInputFrame` is a GL-free value type. `apply_camera_input` rejects mouse
input when ImGui captures the mouse and keyboard input when ImGui captures the
keyboard. All camera input is rejected while ImGuizmo is active or hovered.
The camera's existing mode guards remain the final determinism boundary.

Mouse deltas are converted to orbit radians by a fixed sensitivity. Pan keeps
using `Camera::pan`'s radius-aware scale. Zoom becomes proportional to radius,
using an exponential response, while preserving the existing `[2, 1200]`
clamp. `Camera::reset` restores the original orbit target, angles, and radius
and is ignored outside orbit mode.

## Shared selection

`SelectionState` is owned by `view_main` and borrowed by the HUD. It stores a
sorted unique vector of drone indices plus a primary index. R6 uses
single-selection operations; add/remove/toggle/set operations provide the
multi-selection surface required by R8. Consumers receive a read-only span,
not a synchronized copy. Capacity is reserved once and no selection work is
performed per drone or per frame.

The existing profiler p99 accessors allocated a fresh sort buffer for every HUD
cell. R6 gives every profiler ring preallocated percentile scratch storage so
the default-on Performance HUD remains allocation-free.

## HUD layout and scaling

`compute_hud_layout` is a GL-free responsive layout function. It reserves a
left rail for the future GCS, a center scene/HUD column, and a right inspector
rail. Widths and heights are clamped against the available viewport so the
layout remains usable at high content scales. Default positions and sizes use
`ImGuiCond_FirstUseEver`; operator movement is therefore respected for the
rest of the session.

The HUD reads GLFW content scale at initialization, scales ImGui style metrics,
and loads the default font at a scaled pixel size. Framebuffer picking remains
based on `io.MousePos * io.DisplayFramebufferScale`; layout and font scaling do
not alter that conversion.

## Telemetry convention

`DroneTelemetry::battery` and `health` use the simulation's native `0..100`
percentage convention. Live backends expose those values unchanged. Replay
frames do not contain these fields, so the detail panel explicitly displays
them as unavailable instead of synthesizing values.

## Verification

R6 tests cover camera input priority, scripted-mode determinism, proportional
zoom clamps, shared multi-selection behavior, keyboard navigation, responsive
layout rectangles, and framebuffer mouse conversion without creating a window.
The acceptance script runs `[r6]`, a real-OpenGL viewer smoke, scripted
resolution/profile captures, and the full suite is run before the R6 commit.
