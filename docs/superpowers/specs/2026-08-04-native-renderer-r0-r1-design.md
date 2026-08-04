# Native renderer — phases R0 and R1 design

Date: 2026-08-04
Scope: phases R0 (window and replay) and R1 (assets) of `docs/cpp-renderer-prompt.md`.
Later phases (R2–R5) are out of scope here and get their own specs.

## Context corrections

Three facts contradict `docs/cpp-renderer-prompt.md`. They were verified before
design and the design follows the facts.

1. **`viewer/` is not in this repository.** It lives in the retired application
   at `C:/Users/gundo/Desktop/paralleldronewithoutgazebo/viewer/`, together with
   every asset the prompt cites. That repository's HEAD is `1f7e0ea`; the pinned
   golden-trace oracle `86527bb` is its parent. It is read-only reference here.
2. **The Python simulator is retired** (port notes, Phase 7). The prompt asks for
   a 10,000-drone recording from the Python sim; `drone-sim --record` emits the
   same protocol-v1 JSONL and runs 10,000 drones on CUDA at ~0.25 ms/step, so the
   fixture is generated natively.
3. **The terrain skirt is not a downward skirt.** `Terrain.tsx:157-174` builds a
   frame: a `worldSize * 10` rectangle with a `worldSize` hole punched out, laid
   flat at `y = -0.05`, unlit `0x4f5a3a`. The comment there records that the
   earlier implementation *was* an oversized plane 5 cm under the terrain, and
   that it z-fought wherever the displaced heightmap dipped to ~0, producing
   stipple that read as spurious shadows. The frame version is what shipped.

## Decisions taken

| Decision | Choice |
|---|---|
| Port phases 3–7 (uncommitted) | Commit before any renderer code, then branch |
| Assets | Copied into `assets/` in this repo, tracked with Git LFS |
| `viewer/` | Stays in the Desktop repo; revisit at R4 when packs need it |
| Executable | New `drone-view` target linking `swarm_core` |
| JSONL decode | Hand-rolled `ProtocolDecoder` in `swarm_core` + binary sidecar cache |
| Acceptance | Scripted: CSV profile + PNG screenshot, no eyeballing |

## Architecture

Two new libraries, split on one rule: **GL-free code stays GL-free.**

```
swarm_core            existing; gains ProtocolDecoder in src/net/protocol.cpp
  |- render_core      no glad/GLFW/ImGui include anywhere
  |     coords, manifests, glTF merge, heightmap normals,
  |     obstacle transform math, replay source, camera, CPU timing + CSV
  |- render_gl        the only code that touches GL
  |     window, shaders, buffers, textures, scene passes, HUD, renderer
  |- drone-sim        unchanged; never links GL
  |- drone-view       render_gl + render_core + swarm_core
  |- swarm_tests      gains render_core; every parity value unit-testable
```

The split exists to make parity checkable without a GPU in the loop. Obstacle
placement, manifest parsing, glTF merge and normal derivation are pure functions
asserted against values derived from the TypeScript sources. It also keeps
GLFW/GL out of `drone-sim` and out of CI, so headless CPU-only builds stay
GL-free.

`drone-view` links `swarm_core` from the start even though R0/R1 only replay
recordings. At R3 it constructs a `Simulation` in-process, which is what makes
`cudaGraphicsGLRegisterBuffer` zero-copy possible; a WebSocket-consuming viewer
could not satisfy that requirement.

### Files

```
src/render/coords.hpp              z-up convention; Y-up-GLB to Z-up basis; the Three remap
src/render/assets/manifests.*      drone/terrain/obstacle manifests + variantOverrides
src/render/assets/gltf.*           cgltf load, per-material merge, baked local transforms
src/render/assets/heightmap.*      PNG decode + central-difference normal map
src/render/replay/source.*         JSONL/sidecar to SoA, virtual clock, loop/scrub/speed
src/render/camera.*                orbit camera (z-up) + deterministic scripted path
src/render/profiler.*              CPU stage timers, rolling p99, CSV writer (GL-free)
src/render/gl/gpu_timer.*          GL timer-query bracket, feeds the profiler
src/render/gl/{shader,buffer,texture,context}.*
src/render/window.*                GLFW + input
src/render/instances.*             allocate at reset(n), write in place, never rebuild
src/render/scene.*                 R1: terrain, sky, obstacles
src/render/hud.*                   ImGui HUD + replay controls
src/render/renderer.*              per-frame stage sequencing
src/app/view_main.cpp
src/app/view_options.*
assets/{drones,terrain,sky,obstacles}/   Git LFS, copied from the Desktop repo
third_party/glad/                  vendored generated GL 4.5 core loader
```

### Dependencies

R0 adds **glfw 3.4**, **glm** and **Dear ImGui (docking branch)** through CPM,
consistent with the existing CPM usage. glad is vendored as pre-generated GL 4.5
core sources so no code generator or network fetch is required. ImGui ships no
`CMakeLists.txt`, so a small wrapper target lists its core sources plus the GLFW
and OpenGL3 backends.

R1 adds **cgltf** and **stb_image**, both header-only, `DOWNLOAD_ONLY`.

**ImGuizmo is not added until R5.** Nothing before R5 uses a gizmo.

GLFW, glad, ImGui, ImGuizmo, cgltf, stb_image and glm are exactly the stack the
prompt names. No other rendering dependency is introduced.

## Per-frame data flow (R0)

```
ReplaySource virtual clock -> sample frame -> SoA span (no copy)
   -> InstanceBuffer: write in place into a triple-buffered
      persistent-mapped VBO (GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT),
      one fence per ring slot, glClientWaitSync before slot reuse
   -> glDrawElementsInstanced(cube, n)
   -> ImGui HUD
   -> swap
```

Instance layout is 20 bytes from the start:

```c++
struct Instance {
    float    pos[3];
    float    yaw;
    uint32_t rgba;
};
```

Never a 64-byte mat4. The prompt's compression fallback (quantized position and
packed yaw at 16 bytes) therefore becomes a narrowing rather than a rewrite.

Buffers are sized once in `reset(n)`. The per-frame path performs zero heap
allocation, mirroring the guarantee `tests/test_step_allocations.cpp` already
enforces for the simulation step.

## Parity values

Every value below is reproduced with its source file cited in a comment.

### Coordinates

Native is z-up: `(x, y, z_up)`, matching the simulation. The browser viewer's
`(x, z, y)` remap is documented in `render/coords.hpp` only as a guide for
reading the TypeScript sources; no axis swap appears anywhere else.

GLB models are Y-up. Merged geometry receives a +90 degree X basis change at
load time, applied *before* yaw. Yaw is about world Z, which is Three's Y, so
yaw values transfer unchanged.

### Obstacle placement

The composition from `Obstacles.tsx:154-172`, expressed in z-up:

```
groundZ  = pos.z - (type == box && half_extents ? half_extents[2] : 0)
position = (pos.x + ov.offset[0],  pos.y + ov.offset[2],  groundZ + ov.offset[1])
yaw      = ov.yawDeg about world Z
scale    = base * ov.scale
           base = intrinsic | fit  -> (s, s, s)          s = subtype.scale
                  wire / box       -> (hx*2, hy*2, hz*2)
                  wire / cylinder  -> (r*2, r*2, h)
                  wire / sphere    -> (2r, 2r, 2r)
variant  = obstacle.variant when an integer in [0, count), else index % count
```

The `offset[1]` / `offset[2]` swap is the Y-up to Z-up correction: the manifest's
offsets were tuned in Three space, so tree variant-0's `[0, -4, 0]` sinks the
model 4 m downward, not 4 m along simulation Y. Copying the triple verbatim
would be wrong.

`sizing: "fit"` behaves as `intrinsic`; it is reserved for a future auto-fit path
(`Obstacles.tsx:243`).

The box ground-anchor subtraction exists because the simulation places box `pos.z`
at the collision centre while building GLBs put their origin at the base
(`Obstacles.tsx:161-165`).

The house **aux-mesh blocklist** is ported verbatim — 12 material names, matched
case-sensitively: `Stairs`, `Trash bin`, `Bench`, `Bench arm rests`,
`Street lamp`, `Street lamp base`, `Door`, `Door handles`, `Utility box`,
`Ventilator detail`, `Ground`, `Material`. `Stairs` alone is an ~11k-vertex fire
escape that reads as floating window panels and is paid per instance.

### Variant file resolution

`variants == 1` resolves to `scene.<ext>`; otherwise `variant-0.<ext>` through
`variant-(n-1).<ext>`. The manifest's `extension` hint is tried first (default
`gltf`), falling back to the other format when absent. The tree folder genuinely
mixes `.glb` and `.gltf`, so the fallback is load-bearing. The browser's
HTML-fallback detection is not needed natively — filesystem access has no SPA
fallback — but a real read error is distinguished from a missing file.

Failures are isolated per variant, then per subtype: one broken file must not
drop its siblings (`obstacleLoader.ts:114-118` records that regression).

### Terrain

`worldSize 400`, `maxHeight 2`, `segments 128`, `albedoRepeat 90`,
roughness 0.95, metalness 0.

Normals by central difference (`heightmapNormals.ts`):

```
pixelStep = worldSize / width
dzdx = (h(x+1, y) - h(x-1, y)) / (2 * pixelStep)
dzdy = (h(x, y+1) - h(x, y-1)) / (2 * pixelStep)
n    = normalize(-dzdx, -dzdy, 1)
encoded = round((n * 0.5 + 0.5) * 255), alpha 255
```

Sampling clamps at the borders. A flat sample encodes to `(128, 128, 255, 255)`.

Skirt: a frame with a `400` hole in a `4000` rectangle at `z = -0.05`, unlit
`0x4f5a3a`, neither casting nor receiving shadows, realistic mode only.

Missing heightmap or albedo drops to the debug ground: a `400 x 400` plane at
`z = -0.02` in `0x0a1410` roughness 1, plus a 60-division grid in `0x112211` /
`0x0d1a0d` (`Terrain.tsx:67-77`).

### Lighting and tone mapping

Sun direction at native `(120, 80, 200)`; intensity 1.0 realistic, 1.15 debug.
Ambient `0.10` white realistic, `0.75` `0x8888bb` debug. Shadow map 1024 squared,
orthographic frustum +/-120, near 1, far 500, depth bias -0.0005, normal bias
0.02. Camera default: native `(0, 70, 35)`, fov 55, near 0.1, far 2000.

Tone mapping is Three's `NeutralToneMapping` (Khronos PBR Neutral) at exposure
1.0, ported as its closed form. HDR environment intensity is `0.35` with a
0.35 s ramp; the ramp exists because a single-frame activation reads as a
saturation spike on glossy surfaces (`SceneRoot.tsx` comment).

Debug mode uses `fogExp2(0x080810, 0.006)` and background `0x080810`.

Two stale comments in the source are deliberately **not** reproduced. The comment
at `SceneRoot.tsx:170` claims realistic mode has horizon-coloured distance fog,
but that branch renders only `HdrSky` with no fog node. The code is authoritative.

### Sky — explicit scope cut

R1 delivers the equirectangular HDR as a background cubemap plus SH9 irradiance
for the diffuse environment term. It does **not** deliver a GGX-prefiltered
specular cubemap.

Rationale: terrain and obstacles are roughness 0.95, where specular IBL is very
nearly invisible. The materials that need prefiltered specular are the drone
GLB's glossy `Paint_Gloss_*` set, which carry `KHR_materials_specular` and which
arrive in R2. Deferring keeps R1 focused; the assumption is stated so it can be
overridden.

### Drone appearance (R0 subset)

R0 draws one instanced cube per drone. Status colors apply from the start: armed
`0x00ff88`, crashed `0xff4d4d`, otherwise white. The merged GLB body, shader
rotor spin (`uRPM = 60`, direction alternating `+1/-1` by rotor index, offsets
from `rotor_indices.json` scaled by the manifest's `scale = 0.003`) and the
realistic/debug tint toggle are R2 work. Only yaw (`ori[i][2]`) is applied, per
the browser viewer.

## Error handling

- Missing or unreadable replay file: HUD error banner, empty scene, exit code 2
  in `--frames` mode so scripted runs fail loudly.
- Malformed JSONL line: skipped and counted, count shown in the HUD. Never fatal.
  A recording truncated mid-write is a normal occurrence, not an error.
- Broken obstacle variant: skipped, reported; siblings still load. A subtype with
  no usable variant routes to the primitive-hitbox fallback path.
- Missing terrain assets: debug-grid ground as specified above.
- GL context below 4.5: fail fast, naming the version actually reported.
- Shader compile or link failure: fatal, with numbered source. This is a build
  defect, not a runtime condition.

## Testing

GL-free unit tests join the existing `swarm_tests` target, which gains
`render_core`. No window or GPU is required for any of them.

- `ProtocolDecoder` round-trips `ProtocolEncoder` bitwise at N = 1, 25, 10 000,
  for `meta`, `state` and `obstacles` envelopes.
- Malformed input: truncated line, unknown `type`, missing required key, NaN
  numeric, empty line, and a line whose array lengths disagree with `n`.
- Sidecar cache: a cached read equals a direct parse; a stale format version or
  a source mtime change forces re-parse.
- All four real manifests parse; malformed manifests are rejected with a named
  error rather than silently defaulting.
- **Obstacle transform: the full position, yaw and scale triple asserted for all
  five real variants** (3 tree, 2 house) against values derived from
  `Obstacles.tsx`. This is R1's acceptance criterion in executable form, and it
  is what protects the hand-tuned calibration from silent regression.
- Normal derivation: flat input encodes to `(128, 128, 255, 255)`, plus the slope
  and border-clamp cases from `heightmapNormals.test.ts`.
- glTF merge against the real GLBs: one geometry bucket per material, correct
  baked-transform bounding box, and the blocklist demonstrably dropping `Stairs`.
- Camera path determinism: a given frame index yields an identical matrix, so
  profiling runs are comparable.

## Acceptance

### R0

Fixture generated natively, not from Python:

```
drone-sim  --backend gpu --headless --drones 10000 --duration 10 \
           --scenario none --record out/fixture-10k.jsonl --no-websocket

drone-view --replay out/fixture-10k.jsonl --loop --camera path:orbit \
           --frames 1800 --profile out/r0-profile.csv --screenshot out/r0.png
```

`--scenario none` is required, not incidental. Two independent constraints force
it, and both were verified in the source:

1. `main.cpp:41-44` rejects any scripted scenario unless `--backend cpu`, because
   the flight controller is not CUDA-backed. A 10,000-drone GPU run therefore
   cannot be scripted at all.
2. Every named scenario opens with a formation (`scenario.cpp:109-143` — even
   `orbit`, via `Action::circle`), and each formation calls `plan_transition`,
   which builds a dense `count * count` cost matrix and runs a
   shortest-augmenting-path assignment over the full swarm
   (`transitions.cpp:25-89`). At N = 10,000 that is a 400 MB cost matrix and on
   the order of 1e12 operations, with a fresh pair of `count + 1` vectors
   allocated per row. It is not merely slow, it is infeasible.

`--scenario none` still produces a moving fixture: `main.cpp:79` issues
`takeoff(8.0F)` when unscripted, so the swarm ascends and jostles under mutual
APF avoidance. That is 10,000 moving instances, which is what the fixture is for.

This assignment scaling wall is a property of the simulation, not the renderer,
and fixing it is explicitly out of scope — the renderer observes. It is recorded
here because it constrains every large-N fixture from R0 onward, and because R3's
live 10,000-drone acceptance run will hit the same limit if a scenario is
requested.

The camera flag is `--camera <mode>` throughout: `orbit` for interactive,
`path:orbit` for the deterministic profiling sweep, and `fixed:viewer-default`
for the R1 comparison.

A 10 s fixture looped covers the 30 s verification window; at 30 Hz that is 300
state envelopes of ~1.56 MB each, roughly 470 MB of JSONL and ~174 MB resident as
SoA. Reporting is mean frame time, p99, and dropped-frame count read from the
CSV, plus the PNG inspected to confirm the frame actually rendered. An exit code
alone is not evidence.

Accepts when the 10,000-drone recording plays back at 60 FPS with cubes and the
HUD shows measured timings.

### R1

Two checks, both required:

1. The obstacle transform unit test above passes for all five variants.
2. A genuine side-by-side. `drone-sim --backend cpu --websocket` feeds the Desktop
   repo's Vite viewer at its default camera (Three `[0, 35, 70]`, fov 55),
   captured through Chrome; `drone-view --camera fixed:viewer-default` renders the
   same obstacle set at native `(0, 70, 35)`. Model placement and scale must match
   for every obstacle variant. The obstacle set is the 36 stable defaults
   (`obs-1` .. `obs-36`), so drone count is irrelevant here — a small N keeps the
   comparison quick and keeps the viewer's own 250-drone ceiling out of the way.

## Out of scope

Vulkan or any second graphics backend. macOS. VR. Atmospheric scattering. A
material editor. Animation blending. Networked multi-viewer. Any change to
simulation behaviour. Everything in R2 through R5, including LOD, frustum
culling, shadows for drones, CUDA-GL interop, environment packs and the editor.
Importing `viewer/` into this repository, which is an R4 question.
