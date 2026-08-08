# Native renderer R4 — environment packs

## Outcome

R4 moves world state out of compiled defaults and into versioned environment
directories. The native renderer discovers those directories, exposes them in
the ImGui Render Settings panel, stages a selected pack on a worker, and commits
the complete scene at a frame boundary. `drone-sim` publishes the same default
pack's placements to WebSocket clients. The separate React viewer is updated by
`scripts/r4_sync_browser.ps1` to serve this repository's asset tree directly.

## Pack contract

Each `assets/environments/<id>/pack.json` declares:

- display `name` and integer `version`;
- terrain geometry, heightmap, albedo, and repeat;
- HDR sky exposure and sun azimuth/elevation;
- sun, ambient, and fog values;
- the calibrated obstacle subtype table;
- spawn bounds/default altitude;
- stable, typed obstacle placements matching the protocol-v1 wire shape.

Paths are relative, may refer to immutable assets in a sibling shipped pack,
and may not escape `assets/environments`. Load rejects missing files, duplicate
placement IDs, unknown subtypes/variants, invalid shapes, and malformed values.
The `default` pack owns the migrated binaries. `meadow` and `dusk` deliberately
share them, avoiding another ~50 MB per pack while changing placement, exposure,
sun, ambient, and terrain-repeat data.

## Loading and swap ownership

`render_core` owns the GL-free parser, discovery, validation, and asynchronous
loader. The worker never touches OpenGL. The render thread continues drawing
the old environment until a complete pack is returned. At the next draw
boundary it either reuses compatible GPU assets or creates replacements in
temporary owners, uploads the new static obstacle batches, then changes all
scene owners together. The three shipped packs reuse their immutable terrain,
HDR, and obstacle models, so their commit consists only of small instance
uploads and uniform/state changes.

The commit updates HDR exposure, terrain repeat, sun direction/shadow view,
surface sun and ambient lighting, background color, and obstacle instances.
Renderer diagnostics retain the commit frame and CPU duration. Scripted
`--switch-environment`/`--switch-frame` options make the frame-boundary promise
measurable instead of relying on manual UI observation.

## Simulation and browser synchronization

Obstacle normalization is one shared engine function. `Simulation` and the
live renderer source both bump a monotonic generation after replacement. A
renderer swap pushes the pack placements through that path exactly once.
`drone-sim` now seeds its simulation and WebSocket obstacle generation from
`assets/environments/default/pack.json`, removing the production dependency on
the compiled legacy default field.

The browser sync script points Vite's `publicDir` at this repository's `assets`,
loads terrain and obstacle manifests from the chosen pack (`?environment=id`),
and uses the shared HDR/drone files. No world binary or manifest is copied into
the viewer repository.

## Acceptance

`scripts/r4_acceptance.ps1` runs a live 10,000-drone CUDA session, requests a
pack switch mid-flight, reads the reported commit frame, checks the obstacle
generation advanced, and gates both the scene commit and its complete frame at
16.667 ms. Native unit tests cover all shipped packs, migration invariants,
path containment, malformed placements, asynchronous loading, live generation,
and R4 CLI selection. Browser build and tests validate the shared loader path.
