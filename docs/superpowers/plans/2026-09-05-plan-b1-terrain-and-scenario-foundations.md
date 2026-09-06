# Plan B1 — Terrain and Scenario Foundations Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Load a declarative scenario that places a swarm over real, correctly georeferenced Kaz Dağları terrain, with a module registry that makes the second scenario a JSON file rather than a refactor.

**Architecture:** Geography enters at the edge — a scenario declares a geodetic anchor and everything inside stays local metres, so the physics and renderer are untouched. Terrain widens to 16-bit because the fire model in B2 differentiates it. Scenarios follow the environment-pack precedent exactly: JSON on disk, a parse function that throws `std::invalid_argument`, a discover function, and a registry that selects a module by `type`.

**Tech Stack:** C++20, CMake 3.25+, Catch2, picojson (the JSON library `environment/pack.cpp` already uses), Python 3 for the one-off DEM converter.

**Spec:** `docs/superpowers/specs/2026-09-05-plan-b-wildfire-scenario-design.md` (commit `fdd7706`)

## Plan B roadmap

This is the first of three plans for the wildfire slice. **B2 — Fire and
encirclement** (assignment extraction, `FireState`/`FireModel`, region targets,
perimeter-slot encirclement, water release) and **B3 — Console and acceptance**
(second OS window, layout, scenario golden traces, demo) follow. B2 is written
after B1 lands, because its task detail depends on the extracted assignment
signature and the measured terrain resolution that B1 settles.

## Global Constraints

- **Prerequisite: Plan A tasks 1–8 must be merged** (`docs/superpowers/plans/2026-09-05-plan-a-hardening.md`). B1 does not issue commands, so it is technically independent, but B2 depends on A1 and A3 and there is no reason to interleave.
- **Build and test with the `dev` preset:** `cmake --preset dev`, `cmake --build --preset dev`, `ctest --preset dev --output-on-failure`. Baseline is Plan A's final count; a task is not done if it regresses.
- **Every new test file must be added to the `swarm_tests` target** in `CMakeLists.txt` (source list starts at line 329).
- **Catch2 tag convention:** `TEST_CASE("...", "[b1][topic]")`.
- **picojson is not globally available.** It is added per target with `target_include_directories(<target> PRIVATE "${picojson_SOURCE_DIR}")` (`CMakeLists.txt:159,209`). Any target that compiles `src/sim/scenario/definition.cpp` — including `swarm_tests` — needs that line, or the build fails on `#include <picojson.h>`.
- **Existing 8-bit environment packs must keep working.** `default`, `dusk` and `meadow` are loaded by tests and by the P4 campaign; widening the heightmap is additive.
- **Do not rename the `--scenario` CLI flag or the `RunnerOptions::scenario` field.** Evidence directory names embed it (`backend-cpu_n-3_scenario-none_seed-42`), and `docs/data-manifest.md` records hashes over those paths.
- **No fire, no encirclement, no console work in this plan.** Those are B2 and B3.

## File Structure

**Created:**
- `src/core/geo.hpp`, `src/core/geo.cpp` — geodetic ↔ local ENU, one place only
- `src/sim/scenario/definition.hpp`, `.cpp` — `ScenarioDefinition`, parse, discover
- `src/sim/scenario/module.hpp` — `IScenarioModule`, `ScenarioProgress`
- `src/sim/scenario/registry.hpp`, `.cpp` — type string → module factory
- `scripts/dem_to_heightmap.py` — one-off DEM converter
- `assets/environments/kazdagi/pack.json` + terrain assets
- `assets/scenarios/kazdagi-fire/scenario.json`
- `tests/test_geo.cpp`, `tests/test_scenario_definition.cpp`, `tests/test_scenario_registry.cpp`

**Modified:**
- `src/render/assets/heightmap.hpp`, `.cpp` — 16-bit samples
- `src/render/terrain.cpp` — consume the widened heightmap
- `src/app/scenario.hpp`, `.cpp` — rename `ScenarioRunner` → `ScriptedMissionRunner`
- `src/app/options.hpp`, `.cpp` — `--scenario-file`
- `docs/asset-licenses.md` — DEM provenance
- `CMakeLists.txt` — new sources and tests

---

## Task 1: Geodetic anchor and the local ENU frame

**Files:**
- Create: `src/core/geo.hpp`, `src/core/geo.cpp`, `tests/test_geo.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: nothing
- Produces: `GeodeticAnchor`, `local_from_geodetic`, `geodetic_from_local` — used by Task 5's scenario definition and by B2's fire raster

- [ ] **Step 1: Write the failing test**

Create `tests/test_geo.cpp`:

```cpp
#include "core/geo.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;

TEST_CASE("B1 the anchor maps to the local origin", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 39.7061, 26.8925, 480.0);
    REQUIRE(local.x == Approx(0.0).margin(1e-6));
    REQUIRE(local.y == Approx(0.0).margin(1e-6));
    REQUIRE(local.z == Approx(0.0).margin(1e-6));
}

TEST_CASE("B1 one degree of latitude is about 111 km north", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 40.7061, 26.8925, 480.0);
    REQUIRE(local.x == Approx(0.0).margin(1.0));
    REQUIRE(local.y == Approx(111000.0).margin(700.0));
}

TEST_CASE("B1 east is positive x and shrinks with latitude", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 39.7061, 27.8925, 480.0);
    REQUIRE(local.x > 80000.0);
    REQUIRE(local.x < 90000.0);   // cos(39.7) * 111 km is about 85.5 km
    REQUIRE(local.y == Approx(0.0).margin(1.0));
}

TEST_CASE("B1 the conversion round-trips inside a tactical box", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const glm::dvec3 original{12000.0, -8000.0, 350.0};
    const auto geodetic = drone::geodetic_from_local(anchor, original);
    const auto back = drone::local_from_geodetic(
        anchor, geodetic.x, geodetic.y, geodetic.z);
    REQUIRE(back.x == Approx(original.x).margin(0.5));
    REQUIRE(back.y == Approx(original.y).margin(0.5));
    REQUIRE(back.z == Approx(original.z).margin(0.5));
}
```

Note the argument order convention the tests pin: `geodetic_from_local`
returns `(latitude, longitude, altitude)` in `.x/.y/.z`, while
`local_from_geodetic` returns `(east, north, up)`. Document that in the header
because the two are easy to transpose.

- [ ] **Step 2: Register the test and run it to verify it fails**

Add `tests/test_geo.cpp` to the `swarm_tests` source list and
`src/core/geo.cpp` to whichever target list already carries `src/core/*.cpp`.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: compile error — `core/geo.hpp` does not exist.

- [ ] **Step 3: Write the header**

Create `src/core/geo.hpp`:

```cpp
#pragma once

#include <glm/glm.hpp>

namespace drone {

// A scenario's geographic origin. The tactical world is a local east-north-up
// tangent plane at this point, so SwarmState stays in metres and neither the
// physics nor the renderer knows that geography exists.
//
// Honest limit: horizontal error stays sub-metre across a 30-50 km box, but
// earth curvature accumulates a vertical drop of roughly d^2 / 2R -- about 70 m
// at 30 km. Fire spread is driven by terrain GRADIENT, where that smooth bias
// is negligible and well inside DEM noise. Altitudes in this frame are local,
// not orthometric, and must not be shown to an operator as absolute elevation.
struct GeodeticAnchor {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double ground_altitude_m = 0.0;
};

// Returns (east, north, up) in metres relative to the anchor.
[[nodiscard]] glm::dvec3 local_from_geodetic(
    const GeodeticAnchor& anchor,
    double latitude_deg, double longitude_deg, double altitude_m) noexcept;

// Takes (east, north, up) in metres; returns (latitude_deg, longitude_deg,
// altitude_m). Note the axis order differs from the input above.
[[nodiscard]] glm::dvec3 geodetic_from_local(
    const GeodeticAnchor& anchor, glm::dvec3 local) noexcept;

}  // namespace drone
```

- [ ] **Step 4: Write the implementation**

Create `src/core/geo.cpp`:

```cpp
#include "core/geo.hpp"

#include <cmath>
#include <numbers>

namespace drone {
namespace {

// WGS-84 semi-major axis and first-eccentricity squared.
constexpr double earth_radius_m = 6378137.0;
constexpr double eccentricity_squared = 0.00669437999014;

[[nodiscard]] double radians(double degrees) noexcept {
    return degrees * std::numbers::pi / 180.0;
}

// Metres per degree at this latitude, using the meridian and prime-vertical
// radii of curvature rather than a spherical earth. A sphere is roughly 0.5%
// wrong in latitude at these values, which is 550 m over one degree -- enough
// to misplace a fire perimeter.
struct MetresPerDegree {
    double north = 0.0;
    double east = 0.0;
};

[[nodiscard]] MetresPerDegree scale_at(double latitude_deg) noexcept {
    const double lat = radians(latitude_deg);
    const double sin_lat = std::sin(lat);
    const double denominator = 1.0 - eccentricity_squared * sin_lat * sin_lat;
    const double meridian =
        earth_radius_m * (1.0 - eccentricity_squared) /
        std::pow(denominator, 1.5);
    const double prime_vertical = earth_radius_m / std::sqrt(denominator);
    return {meridian * std::numbers::pi / 180.0,
            prime_vertical * std::cos(lat) * std::numbers::pi / 180.0};
}

}  // namespace

glm::dvec3 local_from_geodetic(
    const GeodeticAnchor& anchor,
    double latitude_deg, double longitude_deg, double altitude_m) noexcept {
    const MetresPerDegree scale = scale_at(anchor.latitude_deg);
    return {
        (longitude_deg - anchor.longitude_deg) * scale.east,
        (latitude_deg - anchor.latitude_deg) * scale.north,
        altitude_m - anchor.ground_altitude_m,
    };
}

glm::dvec3 geodetic_from_local(
    const GeodeticAnchor& anchor, glm::dvec3 local) noexcept {
    const MetresPerDegree scale = scale_at(anchor.latitude_deg);
    return {
        anchor.latitude_deg + local.y / scale.north,
        anchor.longitude_deg + local.x / scale.east,
        anchor.ground_altitude_m + local.z,
    };
}

}  // namespace drone
```

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R geo`
Expected: PASS, all four cases.

- [ ] **Step 6: Commit**

```bash
git add src/core/geo.hpp src/core/geo.cpp tests/test_geo.cpp CMakeLists.txt
git commit -m "feat(core): add geodetic anchoring and the local ENU tangent frame"
```

---

## Task 2: 16-bit heightmaps

**Files:**
- Modify: `src/render/assets/heightmap.hpp`, `src/render/assets/heightmap.cpp`, `src/render/terrain.cpp`
- Test: `tests/test_heightmap.cpp`

**Interfaces:**
- Consumes: nothing
- Produces: `Heightmap::samples` (`std::vector<std::uint16_t>`, full range) — `sample_height` and `derive_normal_map` read it; B2's fire model reads slope through `sample_height`

- [ ] **Step 1: Write the failing test**

Append to `tests/test_heightmap.cpp`:

```cpp
TEST_CASE("B1 an 8-bit heightmap widens without changing its heights", "[b1][heightmap]") {
    drone::render::Heightmap map;
    map.width = 2;
    map.height = 2;
    map.samples = {0, 65535, 0, 65535};   // widened from {0, 255, 0, 255}

    REQUIRE(drone::render::sample_height(map, 0.0F, 0.0F, 100.0F) ==
            Catch::Approx(0.0F).margin(0.01F));
    REQUIRE(drone::render::sample_height(map, 1.0F, 0.0F, 100.0F) ==
            Catch::Approx(100.0F).margin(0.01F));
}

TEST_CASE("B1 16-bit resolves heights an 8-bit map cannot", "[b1][heightmap]") {
    // 1700 m of relief over 65536 levels is 2.6 cm per step; over 256 levels it
    // is 6.6 m, and differentiating that terraced surface produces the slope
    // artefacts the fire model would consume.
    drone::render::Heightmap coarse;
    coarse.width = 2;
    coarse.height = 1;
    coarse.samples = {0, 257};           // one 8-bit step, widened

    drone::render::Heightmap fine;
    fine.width = 2;
    fine.height = 1;
    fine.samples = {0, 1};               // one 16-bit step

    const float coarse_step = drone::render::sample_height(coarse, 1.0F, 0.0F, 1700.0F);
    const float fine_step = drone::render::sample_height(fine, 1.0F, 0.0F, 1700.0F);
    REQUIRE(coarse_step > fine_step * 100.0F);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R heightmap`
Expected: compile error — `Heightmap` has no member `samples`.

- [ ] **Step 3: Widen the representation**

In `src/render/assets/heightmap.hpp`, replace the 8-bit vector:

```cpp
struct Heightmap {
    int width = 0;
    int height = 0;
    // Full-range samples. 8-bit sources are widened on load, so every consumer
    // sees one representation.
    std::vector<std::uint16_t> samples;
};
```

Add `#include <cstdint>`.

- [ ] **Step 4: Widen the loader and the consumers**

In `src/render/assets/heightmap.cpp`:

- `load_heightmap` decodes 16-bit PNGs at full depth and widens 8-bit sources
  with `value * 257` (which maps 0→0 and 255→65535 exactly, unlike `value << 8`).
- `sample_height` divides by `65535.0F` instead of `255.0F`.
- `derive_normal_map` reads `samples` and keeps its RGBA8 output unchanged.

Update every reader of the old `red` member — start from
`grep -rn "\.red" src/`. `src/render/terrain.cpp` is the main one.

If the image decoder in use does not expose 16-bit output, check its API before
changing the call: silently truncating to 8 bits here would defeat the entire
task while leaving the tests green, because the tests construct `Heightmap`
directly rather than decoding a file.

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS, including the existing environment-pack and terrain tests that
load the 8-bit `default`, `dusk` and `meadow` packs.

- [ ] **Step 6: Verify visually that existing packs are unchanged**

```powershell
.\out\build\dev\drone-view.exe --live --backend cpu --drones 50
```

Expected: the Default Village terrain looks identical to before. A widening bug
shows up as terrain that is flat or 256× too tall.

- [ ] **Step 7: Commit**

```bash
git add src/render/assets/heightmap.hpp src/render/assets/heightmap.cpp src/render/terrain.cpp tests/test_heightmap.cpp
git commit -m "feat(terrain): store heightmaps at 16 bits so slope survives 1700 m of relief"
```

---

## Task 3: The Kaz Dağları environment pack

**Files:**
- Create: `scripts/dem_to_heightmap.py`, `assets/environments/kazdagi/pack.json`, `assets/environments/kazdagi/terrain/heightmap.png`
- Modify: `assets/environments/index.json`, `docs/asset-licenses.md`

**Interfaces:**
- Consumes: 16-bit `Heightmap` (Task 2)
- Produces: an environment pack whose `worldSize` and `maxHeight` come from real DEM data — B2's fire model samples its slope

- [ ] **Step 1: Write the converter**

Create `scripts/dem_to_heightmap.py`. It takes a GeoTIFF DEM tile and a
bounding box, and writes a 16-bit greyscale PNG plus the pack numbers:

```python
"""Convert a DEM tile to a 16-bit heightmap and the pack's terrain numbers.

Usage:
  python scripts/dem_to_heightmap.py --dem <tile.tif> \
      --lat 39.7061 --lon 26.8925 --size 30000 --out assets/environments/kazdagi

Prints the worldSize, maxHeight and groundAltitude to paste into pack.json and
scenario.json, so the two files cannot disagree about the same terrain.
"""
```

Sample the DEM on a square grid centred on the anchor, `size` metres across,
using the same metres-per-degree scaling as `src/core/geo.cpp` so the pack and
the runtime agree. Write `(height - minimum) / (maximum - minimum) * 65535` as
16-bit. Print `worldSize` (the size argument), `maxHeight`
(`maximum - minimum`) and `groundAltitude` (`minimum`).

- [ ] **Step 2: Fetch the DEM and run the converter**

Copernicus DEM GLO-30 or SRTM 1-arcsecond covers Kaz Dağları
(≈39.70 N, 26.89 E). A 30 km box at 30 m resolution is about 1000 × 1000
samples.

```bash
python scripts/dem_to_heightmap.py --dem <tile.tif> \
    --lat 39.7061 --lon 26.8925 --size 30000 \
    --out assets/environments/kazdagi
```

- [ ] **Step 3: Record provenance before committing the asset**

Add a row to `docs/asset-licenses.md` with the tile id, the source URL, the
licence, and the retrieval date. That file currently records that *no* asset in
this repository has established redistribution rights; an open-licensed DEM with
documented provenance is the first that does, and it should not be quietly
mixed in with the unresolved ones.

- [ ] **Step 4: Write the pack**

Create `assets/environments/kazdagi/pack.json`, following
`assets/environments/default/pack.json`. Use the converter's printed numbers:

```jsonc
{
  "name": "Kaz Dağları",
  "version": 1,
  "terrain": {
    "worldSize": 30000,
    "maxHeight": 1700,
    "segments": 512,
    "heightmap": "terrain/heightmap.png",
    "albedo": "terrain/forest.jpg",
    "albedoRepeat": 600
  },
  "sky": { "hdr": "sky/sky.hdr", "exposure": 1.0, "sunAzimuth": 120.0, "sunElevation": 40.0 },
  "lighting": { "sunIntensity": 1.0, "ambientIntensity": 0.12, "fogDensity": 0.00004 },
  "obstacles": { "subtypes": {} },
  "spawn": { "defaultAltitude": 60.0 }
}
```

Reuse the sky and albedo assets from an existing pack rather than adding new
unlicensed art — the point of this pack is the terrain.

Register it in `assets/environments/index.json` beside the other three.

- [ ] **Step 5: Measure the render cost of the segment count**

`segments: 512` over 30 km is 58 m per segment, against the default pack's
3.1 m over 400 m. Measure rather than assume:

```powershell
.\out\build\dev\drone-view.exe --live --backend cpu --drones 200
```

Switch to the Kaz Dağları pack in Render Settings and read the Performance HUD.
Record frame CPU mean and p99. If p99 exceeds the 20 ms control tick, halve
`segments` and measure again. Write the chosen value and its measurement into
the commit message — this is the number B2's fire raster resolution will be
argued against.

- [ ] **Step 6: Run the suite**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS. `tests/test_environment_pack.cpp` and
`tests/test_manifests.cpp` parse every pack in `index.json`, so a malformed
`pack.json` fails here.

- [ ] **Step 7: Commit**

```bash
git add scripts/dem_to_heightmap.py assets/environments/kazdagi assets/environments/index.json docs/asset-licenses.md
git commit -m "feat(assets): add the Kaz Daglari environment pack from Copernicus DEM"
```

---

## Task 4: Rename `ScenarioRunner` to `ScriptedMissionRunner`

**Files:**
- Modify: `src/app/scenario.hpp`, `src/app/scenario.cpp`, `src/app/experiment.cpp`, `src/app/main.cpp`, `tests/test_scenario.cpp`, `tests/test_experiment.cpp`
- Do **not** modify: `RunnerOptions::scenario`, the `--scenario` flag, or any evidence path

**Interfaces:**
- Consumes: nothing
- Produces: the name `Scenario` freed for Task 5

- [ ] **Step 1: Understand why this rename is worth doing**

`ScenarioRunner` plays a hardcoded step sequence — `demo`, `patrol`, `survey`,
`orbit`, `showcase`, `arrow_dance`. Task 5 introduces a different concept that
the domain, the business plan and the operator all call a scenario: a world,
an anchor, a swarm, a fire, and success criteria. Two things named "scenario"
meaning different things in one codebase is the worst outcome, so the more
specific concept gets the more specific name.

The CLI flag stays `--scenario NAME`. Evidence directory names embed it
(`backend-cpu_n-3_scenario-none_seed-42`) and `docs/data-manifest.md` records
hashes over those paths; renaming it would invalidate the manifest. The flag
and the class therefore disagree by design — document that in
`src/app/scenario.hpp` so the next reader does not "fix" it.

- [ ] **Step 2: Rename the class**

In `src/app/scenario.hpp`, rename `ScenarioRunner` to `ScriptedMissionRunner`
and add the note above as a comment at the top of the file. Update
`src/app/scenario.cpp` and every call site — the compiler finds them all.

- [ ] **Step 3: Build and run the full suite**

Run: `cmake --build --preset dev && ctest --preset dev --output-on-failure`
Expected: PASS with the same count as before. This is a pure rename; any
behaviour change is a mistake.

- [ ] **Step 4: Verify the CLI and the evidence paths are untouched**

Run: `.\out\build\dev\drone-sim.exe --backend cpu --headless --drones 8 --duration 2 --scenario demo`
Expected: runs as before.

Run: `grep -rn "scenario-none\|options.scenario" src/ | head`
Expected: `RunnerOptions::scenario` and the metadata writer are unchanged.

- [ ] **Step 5: Commit**

```bash
git add src/app/scenario.hpp src/app/scenario.cpp src/app/experiment.cpp src/app/main.cpp tests/test_scenario.cpp tests/test_experiment.cpp
git commit -m "refactor(app): rename ScenarioRunner to ScriptedMissionRunner, freeing the scenario name"
```

---

## Task 5: The scenario definition

**Files:**
- Create: `src/sim/scenario/definition.hpp`, `src/sim/scenario/definition.cpp`, `tests/test_scenario_definition.cpp`, `assets/scenarios/kazdagi-fire/scenario.json`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `GeodeticAnchor` (Task 1)
- Produces:
  - `struct ScenarioDefinition { std::string id, name, type, environment_pack; GeodeticAnchor anchor; SwarmSpawn swarm; picojson::value parameters; picojson::value success; std::filesystem::path directory; }`
  - `ScenarioDefinition parse_scenario(std::string_view json, const std::filesystem::path& directory, std::string id = {})`
  - `std::vector<std::filesystem::path> discover_scenarios(const std::filesystem::path& root)`

- [ ] **Step 1: Write the failing test**

Create `tests/test_scenario_definition.cpp`:

```cpp
#include "sim/scenario/definition.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace {
constexpr const char* kValid = R"({
  "id": "kazdagi-fire",
  "name": "Kaz Dağları wildfire",
  "type": "wildfire",
  "anchor": { "lat": 39.7061, "lon": 26.8925, "groundAltitude": 480 },
  "environmentPack": "kazdagi",
  "swarm": { "count": 200, "spawnRadius": 300, "spawnAltitude": 60 },
  "parameters": { "windSpeed": 6.0 },
  "success": { "perimeterCoverage": 0.8 }
})";
}

TEST_CASE("B1 a scenario parses into its definition", "[b1][scenario]") {
    const auto scenario = drone::parse_scenario(kValid, "assets/scenarios/kazdagi-fire");
    REQUIRE(scenario.id == "kazdagi-fire");
    REQUIRE(scenario.type == "wildfire");
    REQUIRE(scenario.environment_pack == "kazdagi");
    REQUIRE(scenario.anchor.latitude_deg == Catch::Approx(39.7061));
    REQUIRE(scenario.anchor.ground_altitude_m == Catch::Approx(480.0));
    REQUIRE(scenario.swarm.count == 200U);
    REQUIRE(scenario.parameters.get("windSpeed").get<double>() == Catch::Approx(6.0));
}

TEST_CASE("B1 a scenario without a type is rejected", "[b1][scenario]") {
    constexpr const char* missing_type = R"({
      "id": "x", "name": "x",
      "anchor": { "lat": 0, "lon": 0, "groundAltitude": 0 },
      "environmentPack": "default",
      "swarm": { "count": 1, "spawnRadius": 1, "spawnAltitude": 1 }
    })";
    REQUIRE_THROWS_AS(drone::parse_scenario(missing_type, "."),
                      std::invalid_argument);
}

TEST_CASE("B1 a scenario with a zero swarm is rejected", "[b1][scenario]") {
    constexpr const char* empty_swarm = R"({
      "id": "x", "name": "x", "type": "wildfire",
      "anchor": { "lat": 0, "lon": 0, "groundAltitude": 0 },
      "environmentPack": "default",
      "swarm": { "count": 0, "spawnRadius": 1, "spawnAltitude": 1 }
    })";
    REQUIRE_THROWS_AS(drone::parse_scenario(empty_swarm, "."),
                      std::invalid_argument);
}

TEST_CASE("B1 the shipped wildfire scenario parses", "[b1][scenario]") {
    const auto found = drone::discover_scenarios("assets/scenarios");
    REQUIRE_FALSE(found.empty());
}
```

The last case needs the working directory to be the repo root. Follow whatever
`tests/test_environment_pack.cpp` already does to locate `assets/` — reuse that
mechanism rather than inventing a second one.

- [ ] **Step 2: Register and run to verify it fails**

Add `tests/test_scenario_definition.cpp` and `src/sim/scenario/definition.cpp`
to `CMakeLists.txt`.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: compile error — `sim/scenario/definition.hpp` does not exist.

- [ ] **Step 3: Write the header**

Create `src/sim/scenario/definition.hpp`:

```cpp
#pragma once

#include "core/geo.hpp"

#include <picojson.h>

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace drone {

struct SwarmSpawn {
    std::size_t count = 0;
    float spawn_radius_m = 0.0F;
    float spawn_altitude_m = 0.0F;
};

// A scenario is data. `type` selects a module from the registry; `parameters`
// and `success` are that module's business and are not interpreted here.
// Adding a scenario is a JSON file plus a module -- no existing file changes.
struct ScenarioDefinition {
    std::string id;
    std::string name;
    std::string type;
    std::string environment_pack;
    GeodeticAnchor anchor;
    SwarmSpawn swarm;
    // Module-defined; not interpreted here.
    picojson::value parameters;
    picojson::value success;
    std::filesystem::path directory;
};

// Parse failures are std::invalid_argument, matching parse_environment_pack.
[[nodiscard]] ScenarioDefinition parse_scenario(
    std::string_view json, const std::filesystem::path& directory,
    std::string id = {});

[[nodiscard]] std::vector<std::filesystem::path> discover_scenarios(
    const std::filesystem::path& root);

}  // namespace drone
```

- [ ] **Step 4: Write the implementation**

Create `src/sim/scenario/definition.cpp`, mirroring
`src/render/environment/pack.cpp` closely: parse with picojson
(`picojson::parse(value, json)`, then `value.get<picojson::object>()`), and
reuse its `malformed()` helper shape -- a `[[noreturn]]` function that throws
`std::invalid_argument("scenario " + message)` naming the missing or invalid field,
and validate that `type` is non-empty, `environmentPack` is non-empty and
`swarm.count` is at least 1. `parameters` and `success` default to empty
objects when absent. `discover_scenarios` walks one directory level looking for
`scenario.json`, exactly as `discover_environment_packs` does for `pack.json`.

- [ ] **Step 5: Write the shipped scenario**

Create `assets/scenarios/kazdagi-fire/scenario.json` using the anchor and
ground altitude the converter printed in Task 3, so the pack and the scenario
describe the same terrain:

```jsonc
{
  "id": "kazdagi-fire",
  "name": "Kaz Dağları wildfire",
  "type": "wildfire",
  "anchor": { "lat": 39.7061, "lon": 26.8925, "groundAltitude": 480 },
  "environmentPack": "kazdagi",
  "swarm": { "count": 200, "spawnRadius": 300, "spawnAltitude": 60 },
  "parameters": {},
  "success": {}
}
```

`parameters` and `success` stay empty here — B2 fills them when the fire model
exists and can define what they mean.

- [ ] **Step 6: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R scenario`
Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add src/sim/scenario/definition.hpp src/sim/scenario/definition.cpp assets/scenarios tests/test_scenario_definition.cpp CMakeLists.txt
git commit -m "feat(scenario): parse and discover scenario definitions"
```

---

## Task 6: The scenario module registry

**Files:**
- Create: `src/sim/scenario/module.hpp`, `src/sim/scenario/registry.hpp`, `src/sim/scenario/registry.cpp`, `tests/test_scenario_registry.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `ScenarioDefinition` (Task 5), `CommandCenter` (Plan A)
- Produces: `IScenarioModule`, `ScenarioProgress`, `ScenarioRegistry` — B2 registers the wildfire module against this

- [ ] **Step 1: Write the failing test**

Create `tests/test_scenario_registry.cpp`:

```cpp
#include "sim/scenario/registry.hpp"

#include <catch2/catch_test_macros.hpp>

namespace {

class StubModule final : public drone::IScenarioModule {
public:
    [[nodiscard]] std::string_view type() const noexcept override { return "stub"; }
    void configure(const drone::ScenarioDefinition&) override { configured_ = true; }
    void update(double, double) override { ++updates_; }
    void issue_commands(drone::CommandCenter&, std::size_t, double) override {}
    [[nodiscard]] drone::ScenarioProgress progress() const noexcept override {
        return {configured_, static_cast<double>(updates_), false};
    }

private:
    bool configured_ = false;
    std::size_t updates_ = 0;
};

}  // namespace

TEST_CASE("B1 a registered type can be created", "[b1][registry]") {
    drone::ScenarioRegistry registry;
    registry.register_type("stub", [] { return std::make_unique<StubModule>(); });

    drone::ScenarioDefinition definition;
    definition.type = "stub";
    auto module = registry.create(definition);
    REQUIRE(module != nullptr);
    REQUIRE(module->type() == "stub");
    REQUIRE(module->progress().configured);
}

TEST_CASE("B1 an unknown type is reported, not crashed", "[b1][registry]") {
    drone::ScenarioRegistry registry;
    drone::ScenarioDefinition definition;
    definition.type = "no-such-type";
    REQUIRE_THROWS_AS(registry.create(definition), std::invalid_argument);
}

TEST_CASE("B1 registering the same type twice is rejected", "[b1][registry]") {
    drone::ScenarioRegistry registry;
    registry.register_type("stub", [] { return std::make_unique<StubModule>(); });
    REQUIRE_THROWS_AS(
        registry.register_type("stub", [] { return std::make_unique<StubModule>(); }),
        std::invalid_argument);
}
```

- [ ] **Step 2: Register and run to verify it fails**

Add both new sources and the test to `CMakeLists.txt`.
Expected: compile error — `sim/scenario/registry.hpp` does not exist.

- [ ] **Step 3: Write the module interface**

Create `src/sim/scenario/module.hpp`:

```cpp
#pragma once

#include "control/command_center.hpp"
#include "sim/scenario/definition.hpp"

#include <cstddef>
#include <string_view>

namespace drone {

struct ScenarioProgress {
    bool configured = false;
    // Module-defined completion fraction in [0, 1]; B2's wildfire module
    // reports perimeter coverage here.
    double completion = 0.0;
    bool succeeded = false;
};

// A scenario module owns everything type-specific: the world state it
// simulates, and the commands it issues. It reaches the swarm only through
// CommandCenter, so every state change it causes is recorded, gated and
// replayable like an operator action.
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

}  // namespace drone
```

The `issue_commands` signature is the design's load-bearing constraint: a
module cannot touch `Simulation` directly, so Plan A's invariant — every swarm
state change originates from a `CommandRecord` — survives contact with
scenarios.

- [ ] **Step 4: Write the registry**

Create `src/sim/scenario/registry.hpp` and `.cpp`:

```cpp
class ScenarioRegistry {
public:
    using Factory = std::function<std::unique_ptr<IScenarioModule>()>;

    // Throws std::invalid_argument when the type is already registered.
    void register_type(std::string type, Factory factory);

    // Creates and configures the module for this definition. Throws
    // std::invalid_argument when the type is unknown.
    [[nodiscard]] std::unique_ptr<IScenarioModule> create(
        const ScenarioDefinition& definition) const;

    [[nodiscard]] std::vector<std::string_view> known_types() const;

private:
    std::map<std::string, Factory, std::less<>> factories_;
};
```

`create` calls `configure(definition)` before returning, so a caller cannot
forget to.

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R registry`
Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add src/sim/scenario/module.hpp src/sim/scenario/registry.hpp src/sim/scenario/registry.cpp tests/test_scenario_registry.cpp CMakeLists.txt
git commit -m "feat(scenario): add the scenario module interface and type registry"
```

---

## Task 7: Load a scenario from the command line

**Files:**
- Modify: `src/app/options.hpp`, `src/app/options.cpp`, `src/app/main.cpp`, `src/app/view_options.cpp`, `src/app/view_main.cpp`
- Test: `tests/test_options.cpp`, `tests/test_view_options.cpp`

**Interfaces:**
- Consumes: `parse_scenario`, `discover_scenarios`, `ScenarioRegistry`
- Produces: `--scenario-file <path>` on both binaries; the loaded definition selects the environment pack and the swarm size

- [ ] **Step 1: Write the failing test**

Append to `tests/test_options.cpp`:

```cpp
TEST_CASE("B1 a scenario file can be requested", "[b1][options]") {
    const char* argv[] = {"drone-sim", "--scenario-file",
                          "assets/scenarios/kazdagi-fire/scenario.json"};
    const auto options = drone::parse_options(3, argv);
    REQUIRE(options.scenario_file == "assets/scenarios/kazdagi-fire/scenario.json");
}

TEST_CASE("B1 the scripted mission flag is unaffected", "[b1][options]") {
    const char* argv[] = {"drone-sim", "--scenario", "demo"};
    const auto options = drone::parse_options(3, argv);
    REQUIRE(options.scenario == "demo");
    REQUIRE(options.scenario_file.empty());
}
```

The second case is the regression pin for the flag collision: `--scenario` and
`--scenario-file` mean different things and must not be confused by a prefix
match in the parser.

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R options`
Expected: compile error — `scenario_file` is not a member.

- [ ] **Step 3: Add the option**

Add `std::string scenario_file;` to `RunnerOptions` and the equivalent to the
viewer's options struct. Parse `--scenario-file` with an exact string
comparison, and add a usage line that makes the distinction explicit:

```
  --scenario-file PATH       Scenario definition (world, anchor, swarm, type)
  --scenario NAME            Scripted mission: none, demo, patrol, survey, ...
```

- [ ] **Step 4: Wire loading into both binaries**

When `--scenario-file` is set:

1. `parse_scenario` the file.
2. Use `ScenarioDefinition::environment_pack` to select the environment pack
   instead of the default.
3. Use `ScenarioDefinition::swarm.count` as the drone count, and
   `spawn_altitude_m` as the default altitude.
4. Create the module through the registry — which currently knows no types, so
   an unknown type throws `std::invalid_argument` and the binary exits with a
   message naming the type and listing `known_types()`. **That is the correct
   behaviour for B1:** the wildfire module arrives in B2, and until then
   loading the shipped scenario must fail clearly rather than silently doing
   nothing.

- [ ] **Step 5: Run tests and check both failure modes**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

```powershell
.\out\build\dev\drone-sim.exe --backend cpu --headless --duration 2 --scenario-file assets\scenarios\kazdagi-fire\scenario.json
```

Expected: a clear error naming the unregistered `wildfire` type and listing the
known types (an empty list at this point).

```powershell
.\out\build\dev\drone-sim.exe --backend cpu --headless --duration 2 --scenario-file does\not\exist.json
```

Expected: a clear error naming the missing file.

- [ ] **Step 6: Verify the terrain end to end**

Temporarily register a no-op module for type `wildfire` in `view_main.cpp`,
launch the viewer with the scenario file, and confirm the Kaz Dağları terrain
loads with 200 drones over it. Remove the temporary registration before
committing — it belongs to B2.

```powershell
.\out\build\dev\drone-view.exe --live --backend cpu --scenario-file assets\scenarios\kazdagi-fire\scenario.json
```

Expected: mountainous terrain, not the default village; the swarm spawns at the
scenario's altitude.

- [ ] **Step 7: Commit**

```bash
git add src/app/options.hpp src/app/options.cpp src/app/main.cpp src/app/view_options.cpp src/app/view_main.cpp tests/test_options.cpp tests/test_view_options.cpp
git commit -m "feat(app): load a scenario definition with --scenario-file"
```

---

## Self-review notes

**Spec coverage.** §1 world model → Tasks 1–3. §2 scenarios as data → Tasks 4–7.
§3 fire, §4 swarm response, §5 console and §6 testing are B2 and B3 by the
roadmap above, not gaps.

**Deliberate deferral.** Task 7 leaves the shipped scenario unloadable, because
its `wildfire` type has no module until B2. This is stated in Step 4 rather
than hidden: a clear failure that names the missing type is the correct end
state for this plan, and the alternative — a placeholder module that silently
does nothing — would make B2 harder to verify.

**Type consistency.** `GeodeticAnchor` (Task 1) is used unchanged in Tasks 5
and 6. `Heightmap::samples` (Task 2) is consumed by Task 3's pack. The
`ScenarioDefinition` fields defined in Task 5 are the ones Task 6's registry and
Task 7's loader read. `IScenarioModule::issue_commands` takes `CommandCenter&`,
matching the class Plan A modifies.

**One risk carried forward.** Task 2's widening is only genuinely 16-bit if the
image decoder can produce 16-bit output; Step 4 flags that explicitly because
the tests construct `Heightmap` directly and would stay green over a truncating
loader.
