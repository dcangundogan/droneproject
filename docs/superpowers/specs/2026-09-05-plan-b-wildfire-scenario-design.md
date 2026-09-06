# Design — Plan B: the wildfire scenario and the scenario subsystem

Date: 2026-09-05
Status: approved for implementation planning
Depends on: `docs/superpowers/specs/2026-09-05-plan-a-hardening-design.md`
Source findings: `docs/superpowers/specs/2026-09-05-product-audit.md`

## Why this exists

The product is sold on a capability it does not have. The business plan names
dynamic fire-front encirclement as the technical entry barrier in the wildfire
segment, and the audit found it unbuilt. That segment is also where the
differentiation thesis lives: it has no commercial equivalent in the national
market, its buyer is an operations chief rather than an engineer, and it is
sold by demonstration rather than by document. A working Kaz Dağları demo is
therefore both the product's first real capability and its primary sales
material.

This design covers the first vertical slice: one fire, one swarm, one
encirclement, one demo — and the scenario subsystem underneath it, built so
the second scenario costs a JSON file and a module rather than a refactor.

## Scope

**In:** geodetic anchoring and 16-bit terrain; scenarios as data with a module
registry; the fire-front subsystem behind a stable interface; region and
predicate command targets; perimeter-slot encirclement; water release with a
configurable effect; the operator console in its own OS window; scenario
regression tests.

**Out, and why:**

- **The operational layer.** The two-layer world model is the agreed
  architecture, but Kaz Dağları is roughly 30 km across and fits inside one
  tactical box. Building the operational layer and the hand-off between layers
  now would produce a subsystem this scenario never exercises. It is written
  when the first scenario that needs it — long-range ingress — is built.
- **Refill and return-to-base logistics.** Drones carry a finite tank and land
  when empty. The refill cycle is the shared scheduling layer the agriculture
  scenario also needs, and it should be designed once, deliberately, as its own
  slice.
- **A calibrated suppression model.** Water effect is a configurable input, not
  a claim. See §4.
- **Natural language.** The parser is the slice after this one. This design
  states what it will need but builds none of it.

## 1. World model, coordinate frame, and terrain

### Geodetic anchoring

Every scenario declares a geodetic anchor: latitude, longitude, and a ground
reference altitude. The tactical world is a local east-north-up tangent plane
at that anchor, so **`SwarmState` stays in metres and neither the physics nor
the renderer changes.** Geography enters at the edge of the system, not inside
it.

One new unit, `src/core/geo.hpp` / `.cpp`:

```cpp
struct GeodeticAnchor {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double ground_altitude_m = 0.0;
};

[[nodiscard]] glm::dvec3 local_from_geodetic(
    const GeodeticAnchor& anchor,
    double latitude_deg, double longitude_deg, double altitude_m) noexcept;

[[nodiscard]] glm::dvec3 geodetic_from_local(
    const GeodeticAnchor& anchor, glm::dvec3 local) noexcept;
```

**Honest limit, to be recorded in the header:** a tangent plane keeps horizontal
error sub-metre across a 30–50 km box, but earth curvature accumulates a
vertical drop of roughly `d² / 2R` — about 70 m at 30 km from the anchor. Fire
spread is driven by terrain *gradient*, where that smooth bias is negligible
and well inside DEM noise. Altitudes in this frame are local, not orthometric,
and must not be presented to an operator as absolute elevation.

### Terrain fidelity

`Heightmap` is currently 8-bit single-channel (`std::vector<unsigned char>
red`, `src/render/assets/heightmap.hpp`). Kaz Dağları has roughly 1,700 m of
relief; quantised to 256 levels that is 6.6 m per step, and differentiating a
terraced surface produces slope artefacts that feed straight into the fire
model. **16-bit heightmap support is an accuracy prerequisite for the fire
model, not a cosmetic upgrade.**

`Heightmap` gains a 16-bit sample vector and `sample_height` interpolates from
it; `derive_normal_map` follows. The existing 8-bit packs keep working —
loading widens 8-bit data into the same representation.

`segments` also needs to scale: the default pack uses 128 segments over 400 m,
which at 30 km would be 234 m per segment. Terrain resolution becomes a
function of world size, bounded by the existing LOD budget.

### Data pipeline

Copernicus DEM or SRTM at 30 m resolution covers a 30 km box in roughly
1,000 × 1,000 samples, which fits a 16-bit PNG comfortably. A one-off converter
lives at `scripts/dem_to_heightmap.py`, following the `paper/tools` precedent:
input a DEM tile and a bounding box, output the heightmap plus the
`worldSize` / `maxHeight` values for the pack. Copernicus DEM's licence is open
and its provenance is documented, so this does not deepen the unresolved
`assets/` provenance problem — record it in `docs/asset-licenses.md` with the
tile id and retrieval date.

## 2. Scenarios as data

A scenario is a JSON document, discovered and parsed by the same shape as
environment packs (`parse_environment_pack`, `discover_environment_packs`,
`std::invalid_argument` on malformed input). New unit
`src/sim/scenario/definition.hpp` / `.cpp`, with scenarios at
`assets/scenarios/<id>/scenario.json`.

```jsonc
{
  "id": "kazdagi-fire",
  "name": "Kaz Dağları wildfire",
  "type": "wildfire",
  "anchor": { "lat": 39.7061, "lon": 26.8925, "groundAltitude": 480 },
  "environmentPack": "kazdagi",
  "swarm": { "count": 200, "spawnRadius": 300, "spawnAltitude": 60 },
  "parameters": { /* type-specific; see §3 */ },
  "success": { /* see §6 */ }
}
```

The `type` field selects a **scenario module** from a registry:

```cpp
class IScenarioModule {
public:
    virtual ~IScenarioModule() = default;
    [[nodiscard]] virtual std::string_view type() const noexcept = 0;
    virtual void configure(const ScenarioDefinition& definition) = 0;
    virtual void update(double simulation_time, double delta_seconds) = 0;
    virtual void issue_commands(CommandCenter& center, std::size_t drone_count,
                                double simulation_time) = 0;
    [[nodiscard]] virtual ScenarioProgress progress() const noexcept = 0;
};
```

Adding a scenario is a new module plus a new JSON file, touching no existing
module. This registry is the structural answer to "many more scenarios are
coming": without it, the third scenario turns the code into a chain of
`if (type == …)` branches.

**Authoring** is hand-written JSON for this slice. The environment editor
already demonstrates the in-app editing pattern if scenario authoring later
deserves a UI, but building one now would be scope with no user behind it.

## 3. The fire-front subsystem

### The seam

The swarm must not know how fire is modelled. `FireModel` owns the simulation
of combustion; `FireState` is what everything else reads:

```cpp
enum class BurnState : std::uint8_t { unburnt, burning, burnt };

struct FireState {
    // Raster of burn state and intensity over the tactical box.
    [[nodiscard]] BurnState state_at(std::size_t cell) const noexcept;
    [[nodiscard]] float intensity_at(std::size_t cell) const noexcept;
    [[nodiscard]] std::size_t cell_count() const noexcept;
    [[nodiscard]] glm::vec2 cell_centre(std::size_t cell) const noexcept;

    // The active fire edge, extracted from the raster each update. This is the
    // only thing the swarm layer consumes.
    [[nodiscard]] std::span<const glm::vec2> perimeter() const noexcept;
};
```

The swarm reads `perimeter()`. Water release writes into the raster. Replacing
the model — with a cell-based fuel model, or with recorded OGM data — changes
neither consumer. This seam is the reason the simple model in this slice is not
a dead end.

### The model in this slice

Elliptical growth biased by wind and slope. A cell ignites when accumulated
heat from burning neighbours crosses a threshold; the contribution from each
neighbour is scaled by alignment with the wind vector and by the uphill
component of the terrain gradient sampled from the DEM. The directional
distortion reproduces the elliptical front shape the wildfire literature
describes, which makes it a defensible *family* of model without claiming
calibration.

Scenario parameters: ignition points, wind vector (with an optional timetable),
spread rate coefficient, wind and slope weights, cell size.

**What this deliberately is not:** a calibrated rate-of-spread predictor. The
spec records that plainly so that no downstream document — sales deck, paper,
or panel answer — can quietly upgrade it.

## 4. Swarm response

### Region and predicate targets

`CommandTargetKind` gains two members:

```cpp
enum class CommandTargetKind { all, group, selection, single, region, predicate };

struct CommandTarget {
    CommandTargetKind kind = CommandTargetKind::all;
    GroupId group_id = 0;
    std::size_t drone_index = 0;
    // region: centre and radius in local metres
    glm::vec2 centre{0.0F, 0.0F};
    float radius = 0.0F;
    // predicate: nearest_n / above_altitude / in_group_and_region
    PredicateKind predicate = PredicateKind::nearest_n;
    float predicate_value = 0.0F;
    std::size_t predicate_count = 0;
};
```

Resolution happens inside `CommandCenter::resolve`, which already returns a
sorted, deduplicated index vector. **Everything downstream — the queue, the
per-drone concurrency rule, cancellation, history, and the sidecar — therefore
works unchanged.** This is the payoff from Plan A: the command layer was made
correct first, so extending what a command can *address* is a local change.

Resolving a region or predicate requires drone positions, which `resolve` does
not have today. `CommandCenter::issue` gains an optional position span,
supplied by `LiveSource`, which already owns the simulation. Targets that do
not need positions ignore it.

### Extracting the assignment solver

The optimal assignment the business plan attributes to the Hungarian family
exists and matches the SciPy oracle — but it is buried inside
`Simulation::install_transition` (`src/sim/transitions.cpp:27-98`) over a
square cost matrix built from drone-to-slot distance, and cannot be called from
anywhere else.

It moves to `src/sim/assignment.hpp` / `.cpp`:

```cpp
// Minimum-cost assignment over a rows x columns dense cost matrix.
// Returns, for each row, the column it was assigned, or `columns` when the row
// is unassigned (possible when rows > columns).
[[nodiscard]] std::vector<std::size_t> solve_assignment(
    std::span<const float> costs, std::size_t rows, std::size_t columns);
```

`install_transition` becomes a caller. This must be behaviour-preserving —
`tests/test_golden_trace.cpp` and the P4 campaign both depend on the current
assignment — so the extraction lands as its own step with the traces green
before anything new consumes it. The rectangular case is new: encirclement
assigns N drones to K perimeter slots where the two rarely match.

### Encirclement

Perimeter-slot assignment, re-solved on a cadence:

1. Sample `FireState::perimeter()` into K slots at fixed arc spacing, offset
   outward from the fire edge by a standoff distance.
2. Build the N × K cost matrix from estimated travel time.
3. Solve with `solve_assignment`.
4. Issue one `move_to` per assigned drone through `CommandCenter`.
5. Re-solve every `reassignment_period` seconds, and only accept a drone's new
   slot when it improves cost by more than a hysteresis margin — otherwise the
   moving front causes continuous reassignment thrash.

Chosen over Voronoi coverage and boundary tracking because it reuses the
existing solver, is deterministic and therefore pinnable by a golden trace, and
is explainable to a fire-service buyer in one sentence: each drone is assigned a
point on the front. For the one capability the product claims as its barrier,
being able to *demonstrate and defend* the behaviour outweighs elegance.

### Water release

A drone at its slot releases its tank; raster cells within a release radius have
their intensity reduced by a configurable factor. Tank capacity is finite and a
drone lands when empty.

**The effectiveness factor is an input, not a result.** When a fire service asks
how much water produces how much effect, the answer is that they supply the
number and the simulation propagates it. Inventing a suppression coefficient
without calibration data would be the single most attackable claim in the
product, so the parameter is named, surfaced in the scenario JSON, and shown in
the console.

## 5. The operator console

The GCS moves into its own OS window through ImGui multi-viewport
(`ImGuiConfigFlags_ViewportsEnable` plus `UpdatePlatformWindows` /
`RenderPlatformWindowsDefault` in the render loop). Docking is already enabled
at `src/render/hud.cpp:581`; viewports are one flag and a backend call away, so
the mechanism is cheap. What is not cheap, and is the actual work here, is the
layout.

**The section dropdown is removed.** An operations chief cannot answer "is the
swarm healthy" while looking at the mission panel. Three fixed regions:

- **Situation** — the tactical map: fire perimeter, burnt area, swarm, groups,
  alerts. Legibility at scale is solved here by density binning rather than one
  marker per drone, because at 10,000 drones the current map is a solid field.
- **Command** — target, verb, parameters, and the abort control from Plan A,
  sized as the most prominent element in the region.
- **Status** — one line, semantically coloured: drones active, tank state,
  perimeter coverage, alerts.

The console reuses `FeedbackLog` and `FeedbackSeverity` from Plan A. That is why
Plan A builds the mechanism and Plan B builds the layout — the split keeps the
console redesign from being done twice.

The main window keeps the 3D view and the developer panels, which are hidden by
default rather than removed.

## 6. Testing and acceptance

### Scenario regression traces

The pattern already exists for the simulation: `tests/test_golden_trace.cpp`
against `tests/data/*.bin`, regenerated by `scripts/export_golden_traces.py`.
Scenarios get the same treatment — a scenario runs headless from a fixed seed
for a fixed duration, and the fire raster plus swarm state are serialised and
compared against a committed fixture.

This is the only mechanism that will keep "dynamic encirclement works" true
over time. Without it the claim is untestable, which is the same position the
audit found the product in.

### Slice acceptance

The slice is done when a person can run one command and watch:

1. A fire ignites at the scenario's ignition points and spreads uphill and
   downwind over real Kaz Dağları terrain.
2. A swarm launches, distributes itself around the front, and holds station as
   the front moves and changes shape.
3. Drones release water; the front visibly recedes where they do.
4. Empty drones land and the remaining swarm redistributes.
5. The console shows the front, the swarm, tank state and coverage, in its own
   window, with an abort that works.

### Success criteria in the scenario file

`ScenarioProgress` reports measurable quantities — perimeter coverage fraction,
area burnt, time to first contact, drones lost. The scenario's `success` block
declares thresholds. These are the numbers the regression trace pins and the
demo reports; they are simulation outputs, not claims about real fire.

## Dependencies on Plan A

This design assumes Plan A has landed:

- **A1** — abort and per-drone concurrency. Encirclement issues many commands to
  disjoint drone subsets, which the pre-A1 single-active-command queue cannot
  express; and a scenario that commands hundreds of drones needs a working stop.
- **A3** — every state change originating from a `CommandRecord`, so a scenario
  run is replayable and the regression trace is meaningful.
- **A4** — `FeedbackLog` and `FeedbackSeverity`, reused by the console.
- **A2** — the Latin Extended-A font, without which a Turkish console cannot
  render its own labels.

Plan B should not start before A1 and A3 are merged.

## Risks

- **Assignment extraction is behaviour-sensitive.** `install_transition` is
  covered by golden traces and the P4 campaign. The extraction must be a
  standalone, provably behaviour-preserving step; a trace diff here means the
  refactor changed the solver, not that the fixture is stale.
- **Reassignment thrash.** A moving front re-solved too eagerly produces drones
  that oscillate between slots and never arrive. The hysteresis margin and the
  reassignment period are the controls; both are scenario parameters so they can
  be tuned without a rebuild.
- **Terrain resolution against the render budget.** A 30 km box at usable
  segment density may exceed the LOD budget the renderer was tuned for at 400 m.
  Measure before committing to a segment count.
- **The demo is the sales material.** Its failure mode is not a crash but
  looking unimpressive — a swarm that mills around instead of visibly
  encircling. Budget time for the visual reading of the behaviour, not only its
  correctness.

## What this design does not settle

The natural-language command layer. This slice gives it what it will need: a
command surface that can address a region, a scenario model with named places
and parameters, a confirm-before-execute point established by Plan A, and a
console with somewhere to put a text field. The parser, the Turkish command
dataset, and the accuracy measurement are the next slice.
