# Prompt — Native C++ renderer and environment system

> Companion to `docs/cpp-port-prompt.md`. Paste this whole file as the opening
> message of a fresh session. Read the port prompt first; this track shares its
> build system, coding rules, and working agreement.

---

## Mission

Build a native real-time renderer for the drone swarm, in the same process as
the C++ engine, with three requirements:

1. **10,000 drones at 60 FPS** (16.6 ms budget: ≤ 8 ms GPU, ≤ 2 ms CPU render
   thread, the rest belongs to the simulation).
2. **Swappable environments** — terrain, sky, obstacle set and lighting are
   declared in an *environment pack* on disk, selected at runtime from the UI,
   loaded without restarting.
3. **In-app environment editing** — place, move, rotate and delete obstacles
   with a gizmo, tune terrain parameters, save the result back as a pack, and
   push the obstacle set into the live simulation.

The existing browser viewer (`viewer/`) stays alive and unchanged — the
WebSocket server keeps serving it. This renderer is an *additional* window, not
a replacement, and the two must be able to run at the same time.

---

## Why native, and what the browser viewer proved

`viewer/` is a working React + Three.js app (6.9k LOC with tests) that tops out
near 250 drones. Diagnose before you build — the causes are known and every one
of them is a rule for the native renderer:

| Browser bottleneck | Native rule it implies |
|---|---|
| `Drones.tsx:118` / `Rotors.tsx:182` call `clearInstances()` + `addInstances(n, cb)` **every frame**, with `createEntities: true` allocating a JS object per instance | Instance buffers are allocated once at `reset(n)` and **written in place**. No per-frame rebuild, no per-instance host object, ever. |
| Wire format is JSON with nested arrays (`pos: Vec3[]`, `schema.ts:14`) — at 10k × 30 Hz that is ~100 MB/s of text parsing | The renderer reads simulation state **directly from device memory**. No serialization at all on this path. |
| 4 separate rotor instanced meshes, each doing quaternion math per instance on the CPU | Rotor spin is a vertex-shader rotation driven by one uniform. Zero CPU cost per rotor. |
| `castShadow = true` on bodies doubles instanced draws | Shadow pass renders a reduced LOD, near cascade only. |
| GLB submeshes rendered as separate instanced meshes | Merge the drone GLB into one geometry per LOD at load time. One draw call per LOD. |

Read `viewer/src/scene/Drones.tsx`, `Rotors.tsx`, `Terrain.tsx`,
`Obstacles.tsx`, `SceneRoot.tsx` and `viewer/src/ui/ObstacleInspector.tsx`
before writing anything. They encode a lot of solved problems — model
alignment, rotor indices, terrain skirt geometry, coordinate mapping — and you
are reimplementing their *behaviour*, not their architecture.

---

## Rendering architecture

**Stack** — keep it small and boring:

- **GLFW** (windowing/input) + **glad** (GL 4.5 core loader). Not Vulkan: the
  workload is a handful of instanced draws, and Vulkan's setup cost buys
  nothing here. Say so in the README so nobody re-litigates it.
- **CUDA–OpenGL interop** (`cudaGraphicsGLRegisterBuffer`) so instance data is
  written by a CUDA kernel straight into the VBO. Positions never touch host
  memory on the render path.
- **Dear ImGui** (docking branch) for all panels, **ImGuizmo** for the editor
  gizmo.
- **cgltf** for GLB/glTF, **stb_image** for PNG/JPG/HDR, **glm** for math.

Add nothing else without asking.

**Per-frame data flow:**

```
CUDA sim state (SoA, device)
   └─ pack_instances kernel ──▶ mapped GL buffer (mat4 or compressed TRS + color)
                                    └─ glDrawElementsInstanced  ×  (LOD levels)
```

The pack kernel converts sim state to instance data: position, yaw, per-drone
tint, LOD/visibility flag. It runs once per rendered frame, not per physics
step. When the CPU backend is active, the same packing runs on the thread pool
and uploads with a persistent-mapped buffer (`GL_MAP_PERSISTENT_BIT`) — no
`glBufferData` per frame.

**LOD** — three levels, distance-thresholded in the pack kernel:

- **L0** full GLB body + spinning rotors (near camera)
- **L1** merged low-poly body, no rotors
- **L2** camera-facing billboard or point sprite

At 10k drones, L0 must be capped by count as well as distance (nearest ~500)
so a camera pulled back to the swarm's edge cannot force 10k full models.
Frustum culling happens in the same kernel — write a compacted instance list.

**Shadows:** one shadow map, near cascade only, L1 geometry, rotors excluded
(they were already `castShadow = false` in the browser viewer for exactly this
reason — see the comment at `Rotors.tsx:154`).

---

## Behaviour that must carry over from the browser viewer

These are not suggestions. They are tuned or debugged values; reproduce them
and cite the source file in a comment.

- **Coordinates.** The simulation is x, y, z-up. The Three.js viewer remaps to
  `(x, z, y)` because Three is y-up. Use **z-up natively** and document the
  convention once, in `render/coords.hpp`. Do not scatter axis swaps.
- **Drone orientation.** Only yaw (`ori[i][2]`) is applied to the body in the
  browser viewer. Match that first; adding roll/pitch is a follow-up, gated on
  a visual check that it doesn't look wrong at swarm scale.
- **Rotor spin.** Vertex-shader Y rotation, `uRPM = 60`, direction alternating
  `+1 / -1` per rotor index. Rotor local offsets come from the model's
  `rotor_indices.json`, scaled by the drone manifest's `scale`.
- **Status colors.** Armed `0x00ff88`, crashed `0xff4d4d`, disarmed/neutral
  white. "Realistic" mode disables the tint entirely so the GLB's own PBR
  materials render — keep that toggle.
- **Obstacle variant calibration.** `viewer/public/assets/obstacles/manifest.json`
  carries `variantOverrides` (`scale`, `offset[3]`, `yawDeg`) per variant, plus
  a `sizing` mode (`intrinsic` / `wire` / `fit`). These were hand-tuned in the
  browser inspector so each GLB lines up with its sim hitbox. Honour all of
  them, byte-identically. Losing this alignment means redoing hours of manual
  calibration.
- **Terrain.** `terrain/manifest.json` gives `worldSize`, `maxHeight`,
  `segments`, `heightmap`, `albedo`. The mesh needs the downward skirt at its
  border — without it you get the visual gap that was fixed in commit
  `f4b35d1`. Sample the heightmap with the same normal reconstruction as
  `viewer/src/data/assets/heightmapNormals.ts`.

---

## Environment packs

An environment is a directory. Everything about the world is data, nothing is
compiled in.

```
environments/
  forest/
    pack.json
    terrain/{heightmap.png, albedo.jpg}
    sky/sky.hdr
    obstacles/{tree/variant-*.glb, house/variant-*.glb}
```

`pack.json` declares:

- `name`, `version`
- `terrain`: worldSize, maxHeight, segments, heightmap path, albedo path
- `sky`: HDR path, exposure, optional sun azimuth/elevation
- `lighting`: sun color/intensity, ambient, fog density and color
- `obstacles`: the subtype table — folder, scale, variants, sizing, per-variant
  overrides — same shape as today's `obstacles/manifest.json`
- `spawn`: swarm spawn area and default altitude
- `obstacle_placements`: the actual instances (id, subtype, variant, type,
  pos, radius/height/half_extents) — matching the wire `Obstacle` shape in
  `viewer/src/data/schema.ts:24`

**Migration is part of the job:** convert the current
`viewer/public/assets/*` manifests plus the default obstacle field built by
`_init_default_obstacles()` in `simulation.py` into a `default/` pack, and make
the browser viewer read the same packs so both renderers stay in sync. One
source of truth for world data.

**Hot swap.** Selecting a pack from the UI must: load the new assets on a
worker thread, keep the old scene rendering until ready, then swap in one
frame, push the new obstacle set into the simulation, and bump the obstacle
generation so the WebSocket clients re-sync. No process restart, no visible
stall longer than one frame. Ship at least three packs so the feature is real
and not theoretical.

---

## The editor

Not a level editor — the minimum that makes the environment genuinely editable.

- **Select** an obstacle by clicking (GPU picking via an ID buffer, not CPU ray
  casts against every mesh).
- **Transform** with ImGuizmo: translate, rotate about z, uniform scale.
  Snapping to the 10 m grid the sim already uses (`_grid_snap_value`) toggled
  with a modifier key.
- **Add / delete** obstacles: pick a subtype and variant from a palette, place
  on the terrain surface.
- **Edit** the hitbox independently of the model — the two can legitimately
  differ, and the `variantOverrides` workflow exists precisely to reconcile
  them. Draw the collision shape as a wireframe overlay, toggleable. This is
  `ObstacleInspector.tsx`'s job, reimplemented natively.
- **Terrain params** live: worldSize, maxHeight, segments.
- **Save** back to `pack.json`, and **Save As** a new pack.

Every edit takes effect in the running simulation immediately, through the
engine's existing obstacle path — `set_obstacles()` semantics: normalize,
bump generation, notify listeners. Do not add a second, parallel way for
obstacles to reach the engine.

**Undo/redo** over the last 50 edit operations. Anything less is unusable in
practice and you will lose work during your own testing.

---

## Panels (ImGui)

Port the browser viewer's UI surface, not its layout:

- HUD: FPS, frame time breakdown (sim / pack / render / UI), drone count, mission time, backend in use, scenario name
- Drone list with search, selection, camera-follow toggle
- Drone detail: position, velocity, battery, health, armed/crashed, target
- Telemetry sparklines for the selected drone
- Settings: realistic/debug mode, LOD thresholds, shadow on/off, show targets, show collision wireframes, show spatial grid
- Replay controls: load a JSONL recording, scrub, play/pause, speed
- Environment: pack selector, editor toggle, save/save-as

**Replay is how you de-risk the schedule.** Implement the JSONL replay source
first, against recordings the *current Python simulator* produces. The whole
renderer can then be built and benchmarked in parallel with the C++ port,
without waiting for the engine. Generate a 10,000-drone recording from the
Python sim (slow, offline, it does not need to be real time) and use it as the
performance fixture.

---

## Performance work — measure, don't assume

Instrument from day one: GPU timer queries per pass (shadow, opaque, UI), CPU
timings per stage, and a rolling p99. Show them in the HUD, and dump them to
CSV with `--profile`.

Budget at 10,000 drones, 1440p:

| Pass | Budget |
|---|---|
| Instance pack (CUDA) | ≤ 0.5 ms |
| Shadow | ≤ 2 ms |
| Opaque (drones + terrain + obstacles) | ≤ 5 ms |
| UI | ≤ 1 ms |
| CPU render thread total | ≤ 2 ms |

Verification runs are scripted, not eyeballed: a fixed camera path over the
10k fixture, 30 seconds, reporting mean/p99 frame time and dropped-frame
count. **Do not report a frame rate you have not measured this way.**

If a budget is missed, the fix order is: reduce L0 count → merge draw calls →
compress instance data (quantized position + packed yaw, 16 bytes/instance
instead of a 64-byte mat4) → reduce shadow resolution. Only after all four,
consider dropping visual features, and ask first.

---

## Phasing

Each phase is its own PR, with the acceptance check run and its output pasted.

**Phase R0 — Window and replay.** GLFW + GL 4.5 + ImGui skeleton, JSONL replay
loader, one instanced cube per drone, orbit camera. *Accepts when:* a 10k-drone
Python recording plays back at 60 FPS with cubes and the HUD shows real timings.

**Phase R1 — Assets.** glTF loading with submesh merge, terrain from heightmap
with skirt, HDR sky, obstacle loading with full `variantOverrides` support.
*Accepts when:* a side-by-side screenshot against the browser viewer shows
matching model placement and scale for every obstacle variant.

**Phase R2 — Drones for real.** Merged GLB body, shader rotor spin, status
tinting, realistic/debug toggle, LOD + frustum culling in the pack kernel,
shadows. *Accepts when:* the 10k fixture holds every budget in the table above.

**Phase R3 — Live engine.** CUDA–GL interop against the C++ engine, zero-copy
instance packing, camera follow, selection. *Accepts when:* a live 10k run
renders at 60 FPS while the simulation holds its own real-time target, and
`nsys` shows no device→host copy on the render path.

**Phase R4 — Environment packs.** Pack format, loader, migration of existing
assets to a `default/` pack, three shipped packs, hot swap, browser viewer
reading the same packs. *Accepts when:* switching packs mid-flight completes
without a stall > 1 frame and the swarm keeps flying.

**Phase R5 — Editor.** GPU picking, gizmo, add/delete, hitbox editing, terrain
params, save/save-as, undo/redo. *Accepts when:* an obstacle placed in the
editor immediately deflects drones in the running sim, and the saved pack
reloads identically.

---

## Out of scope

Vulkan or a second graphics backend. macOS. VR. Physically-based atmospheric
scattering. A material editor. Animation blending. Replacing or refactoring
`viewer/` beyond making it read environment packs. Networked multi-viewer.
Anything that changes simulation behaviour — the renderer observes, it does not
influence, with the single exception of obstacle edits going through the
existing `set_obstacles()` path.
