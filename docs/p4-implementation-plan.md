# P4 Ablation and Experiment Campaign — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: use `superpowers:subagent-driven-development`
> (recommended) or `superpowers:executing-plans` to implement this plan
> task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a controller-ablation axis and a formation-density axis to the
existing experiment infrastructure, then run and aggregate the P4 campaign
exactly as `docs/p4-campaign-design.md` precommits it.

**Architecture:** The ablations are configuration variants, not new controller
code. One new translation unit (`src/core/ablation.*`) maps an ablation name to
an in-place edit of `SimulationConfig`; `Simulation` applies it in its
constructor, at the single point where the config is built and handed to both
`ControllerCpu` and the CUDA facade. Everything downstream — the CLI, the
metadata sidecar, the batch runner, the aggregator — carries the ablation as
one more axis value. The campaign itself is run by extending
`scripts/run_experiments.ps1` and adding a block orchestrator that stages
expensive blocks the way `scripts/p3_acceptance.ps1` stages its large cells.

**Tech Stack:** C++20 (MSVC 19.44 / MinGW GCC), CUDA 12.9, CMake presets
(`dev`, `windows-cuda`), Catch2 v3, Windows PowerShell 5.1, Python 3.9
(standard library only — no NumPy, no SciPy, no pytest on this machine).

**Spec:** `docs/p4-campaign-design.md` (approved 2026-08-30). Read it with this
plan; every threshold, seed set, repeat count and statistical method here is
quoted from it and may not be changed in response to a measurement.

**Plan location note:** the writing-plans default is
`docs/superpowers/plans/`, but that directory is user-owned and the controlling
prompt forbids writing there, so this plan lives beside the design record in
`docs/`.

## Global Constraints

- **Baselines that must not regress:** `dev` 225/225, `windows-cuda` 257/257.
  New tests are additive.
- **Must not change:** `tests/test_golden_trace.cpp`,
  `tests/test_phase3_trajectory.cpp`, `tests/test_seeded_initialization.cpp`,
  `tests/test_step_allocations.cpp`, any P3 tolerance or gate, the seed-42
  layout, any renderer code, any CUDA kernel.
- **No `.py` files under `scripts/`** — `tests/check_retirement.cmake` gates
  that directory. Python tooling goes in `paper/tools/`.
- **No second runner and no second aggregator.** Extend
  `scripts/run_experiments.ps1` and `paper/tools/aggregate_metrics.py`.
- **Raw data is immutable.** Never edit, re-run over, or delete a recorded raw
  CSV. Cleaning and aggregation write to `docs/evidence/p4-aggregate/`.
- **No tag, no push, no release. Never stash, reset, revert, or discard work.**
- **Ablations are not baselines** (claim C16). No output may say
  "multi-algorithm", "baseline method", ORCA, CBF, or MPC.
- **Seeds:** stochastic blocks use `1001..1030`; ten-repeat blocks use
  `1001..1010`. Seed 42 is excluded from every stochastic sample and appears
  only in the parity cells.
- **Every campaign run passes `--scenario-no-loop`.** Without it
  `completion_time` is never set and criterion S1 can never be satisfied.
- Commit at the end of every task with its tests green.
- Python is 3.9: no `match`, no `X | Y` runtime unions outside
  `from __future__ import annotations`, no `Path.write_text(newline=...)`.
- Every file written under `docs/evidence/` must use LF line endings — see
  commit `5b9834d`. In Python use `open(path, "w", newline="\n")` and
  `csv.writer(..., lineterminator="\n")`; in PowerShell join with `` `n `` and
  use `WriteAllText`, never `WriteAllLines`.

---

## File Structure

| File | Status | Responsibility |
|---|---|---|
| `src/core/ablation.hpp` | Create | `ControllerAblation` enum, name parsing, config mutation declaration |
| `src/core/ablation.cpp` | Create | The four knob edits and the name table — the single definition of what each ablation *is* |
| `src/sim/simulation.hpp` | Modify | Constructor takes `ControllerAblation`; expose `config()` for tests |
| `src/sim/simulation.cpp` | Modify | `make_config` applies the ablation; formation-spacing override stored |
| `src/sim/subset_control.cpp` | Modify | Grid/V/column/arrow/rings spacing honours the override |
| `src/sim/formations.cpp` | Modify | Same override on the whole-swarm formation entry points |
| `src/app/options.hpp` | Modify | `RunnerOptions.controller`, `RunnerOptions.formation_spacing` |
| `src/app/options.cpp` | Modify | `--controller`, `--formation-spacing` parsing and usage text |
| `src/app/main.cpp` | Modify | Pass both through to `Simulation` |
| `src/app/run_metadata.hpp/.cpp` | Modify | Record both in the `p2-metadata-v1` sidecar |
| `src/app/p3_parity_main.cpp` | Modify | `--controller` on the parity harness, recorded in its manifest |
| `tests/test_controller_ablation.cpp` | Create | Two-obligation inertness proofs, CPU |
| `tests/test_cuda_controller_ablation.cpp` | Create | Same ablations, device controller |
| `tests/test_options.cpp` | Modify | CLI coverage for the two new options |
| `scripts/run_experiments.ps1` | Modify | Controller and density axes, no-loop, immutability, timeout, raw manifest |
| `scripts/p4_ablation_parity.ps1` | Create | Block E: the four ablation parity cells |
| `scripts/p4_campaign.ps1` | Create | Block orchestrator with staging and the halt rule |
| `paper/tools/aggregate_metrics.py` | Modify | Group by the new axes; add the Student-t interval |
| `paper/tools/test_aggregate_metrics.py` | Modify | Cover the new axes and the P2 non-regression |
| `paper/tools/p4_statistics.py` | Create | Run-level S1–S6, Wilson/Welch/Newcombe/Mann-Whitney, Holm–Bonferroni, exclusions |
| `paper/tools/test_p4_statistics.py` | Create | Hand-calculated fixtures for every statistic |
| `paper/tools/p4_figures.py` | Create | Box plots and scalability curves from aggregate CSVs only |
| `docs/evidence/p4-ablation-campaign.md` | Create | The evidence record |
| `CMakeLists.txt` | Modify | Register the new sources, tests and tool tests |

---

## Task 1: Ablation definition and the single injection point

**Files:**
- Create: `src/core/ablation.hpp`, `src/core/ablation.cpp`
- Create: `tests/test_controller_ablation.cpp`
- Modify: `src/sim/simulation.hpp` (constructors, `config()` accessor)
- Modify: `src/sim/simulation.cpp:16-20` (`make_config`), `:46-52`, `:74-75`
- Modify: `CMakeLists.txt` (add `src/core/ablation.cpp` to `swarm_core`, add
  `tests/test_controller_ablation.cpp` to `swarm_tests`)

**Interfaces:**
- Consumes: `drone::SimulationConfig` from `src/core/config.hpp`.
- Produces:
  - `enum class drone::ControllerAblation { apf_full, apf_no_tangent, apf_no_lookahead, apf_no_closing_rate, apf_naive }`
  - `bool drone::parse_controller_ablation(std::string_view, ControllerAblation&) noexcept`
  - `std::string_view drone::controller_ablation_name(ControllerAblation) noexcept`
  - `std::string_view drone::controller_ablation_names() noexcept`
  - `void drone::apply_controller_ablation(SimulationConfig&, ControllerAblation) noexcept`
  - `drone::Simulation(std::size_t, BackendKind, NeighborSearch, std::uint64_t, ControllerAblation)`
  - `const SimulationConfig& drone::Simulation::config() const noexcept`

- [ ] **Step 1: Write the failing test**

Create `tests/test_controller_ablation.cpp` with the name-mapping and
composition cases. The composition case is what proves `apf-naive` is exactly
the three single ablations and nothing more:

```cpp
#include "core/ablation.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("P4 ablation names round-trip", "[p4][ablation]") {
    for (const auto* name : {"apf-full", "apf-no-tangent", "apf-no-lookahead",
                             "apf-no-closing-rate", "apf-naive"}) {
        drone::ControllerAblation ablation{};
        REQUIRE(drone::parse_controller_ablation(name, ablation));
        REQUIRE(drone::controller_ablation_name(ablation) == name);
    }
    drone::ControllerAblation unused{};
    REQUIRE_FALSE(drone::parse_controller_ablation("orca", unused));
    REQUIRE_FALSE(drone::parse_controller_ablation("", unused));
}

TEST_CASE("P4 ablations zero exactly their own knobs", "[p4][ablation]") {
    const drone::SimulationConfig defaults;
    REQUIRE(defaults.obstacle_tangent_gain == 8.0F);
    REQUIRE(defaults.obstacle_lookahead_time == 0.4F);
    REQUIRE(defaults.drone_approach_boost == 1.5F);
    REQUIRE(defaults.obstacle_approach_boost == 3.5F);

    auto tangent = defaults;
    drone::apply_controller_ablation(
        tangent, drone::ControllerAblation::apf_no_tangent);
    REQUIRE(tangent.obstacle_tangent_gain == 0.0F);
    REQUIRE(tangent.obstacle_lookahead_time == defaults.obstacle_lookahead_time);
    REQUIRE(tangent.drone_approach_boost == defaults.drone_approach_boost);
    REQUIRE(tangent.obstacle_approach_boost == defaults.obstacle_approach_boost);

    auto lookahead = defaults;
    drone::apply_controller_ablation(
        lookahead, drone::ControllerAblation::apf_no_lookahead);
    REQUIRE(lookahead.obstacle_lookahead_time == 0.0F);
    REQUIRE(lookahead.obstacle_tangent_gain == defaults.obstacle_tangent_gain);

    auto closing = defaults;
    drone::apply_controller_ablation(
        closing, drone::ControllerAblation::apf_no_closing_rate);
    REQUIRE(closing.drone_approach_boost == 0.0F);
    REQUIRE(closing.obstacle_approach_boost == 0.0F);
    REQUIRE(closing.obstacle_tangent_gain == defaults.obstacle_tangent_gain);
    REQUIRE(closing.obstacle_lookahead_time == defaults.obstacle_lookahead_time);
}

TEST_CASE("P4 apf-naive is exactly the composition of the three ablations",
          "[p4][ablation]") {
    drone::SimulationConfig composed;
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_tangent);
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_lookahead);
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_closing_rate);

    drone::SimulationConfig naive;
    drone::apply_controller_ablation(
        naive, drone::ControllerAblation::apf_naive);

    REQUIRE(naive.obstacle_tangent_gain == composed.obstacle_tangent_gain);
    REQUIRE(naive.obstacle_lookahead_time == composed.obstacle_lookahead_time);
    REQUIRE(naive.drone_approach_boost == composed.drone_approach_boost);
    REQUIRE(naive.obstacle_approach_boost == composed.obstacle_approach_boost);
    // Nothing outside the four knobs may move.
    const drone::SimulationConfig defaults;
    REQUIRE(naive.apf_repulsion_gain == defaults.apf_repulsion_gain);
    REQUIRE(naive.obstacle_repulsion_gain == defaults.obstacle_repulsion_gain);
    REQUIRE(naive.avoidance_radius == defaults.avoidance_radius);
    REQUIRE(naive.obstacle_avoidance_margin == defaults.obstacle_avoidance_margin);
    REQUIRE(naive.collision_radius == defaults.collision_radius);
}

TEST_CASE("P4 Simulation carries the ablation into its config",
          "[p4][ablation]") {
    drone::Simulation full(8);
    REQUIRE(full.config().obstacle_tangent_gain == 8.0F);

    drone::Simulation naive(
        8, drone::BackendKind::cpu_parallel,
        drone::NeighborSearch::spatial_grid, 42U,
        drone::ControllerAblation::apf_naive);
    REQUIRE(naive.config().obstacle_tangent_gain == 0.0F);
    REQUIRE(naive.config().obstacle_lookahead_time == 0.0F);
    REQUIRE(naive.config().drone_approach_boost == 0.0F);
    REQUIRE(naive.config().obstacle_approach_boost == 0.0F);
}
```

- [ ] **Step 2: Run the test to verify it fails**

```bash
cmake --build --preset dev --target swarm_tests
```

Expected: compile failure, `core/ablation.hpp: No such file or directory`.

- [ ] **Step 3: Write `src/core/ablation.hpp`**

```cpp
#pragma once

#include <string_view>

#include "core/config.hpp"

namespace drone {

// P4 controller ablations. These are variants of ONE APF controller family
// obtained by zeroing individual gains; they are not separate baseline
// algorithms and must never be presented as ORCA, CBF, MPC, or as evidence of
// a multi-algorithm platform. See claim C16 in docs/paper-claims.md and
// docs/p4-campaign-design.md section 2.
enum class ControllerAblation {
    apf_full,
    apf_no_tangent,
    apf_no_lookahead,
    apf_no_closing_rate,
    apf_naive,
};

[[nodiscard]] bool parse_controller_ablation(
    std::string_view name, ControllerAblation& out) noexcept;
[[nodiscard]] std::string_view controller_ablation_name(
    ControllerAblation ablation) noexcept;
[[nodiscard]] std::string_view controller_ablation_names() noexcept;

// Applies the ablation in place. Every field outside the four documented knobs
// is left untouched, so an ablation is exactly its table row and nothing else.
// Idempotent, and composable: applying the three single ablations in any order
// yields apf_naive.
void apply_controller_ablation(
    SimulationConfig& config, ControllerAblation ablation) noexcept;

}  // namespace drone
```

- [ ] **Step 4: Write `src/core/ablation.cpp`**

```cpp
#include "core/ablation.hpp"

namespace drone {

bool parse_controller_ablation(
    std::string_view name, ControllerAblation& out) noexcept {
    if (name == "apf-full") {
        out = ControllerAblation::apf_full;
    } else if (name == "apf-no-tangent") {
        out = ControllerAblation::apf_no_tangent;
    } else if (name == "apf-no-lookahead") {
        out = ControllerAblation::apf_no_lookahead;
    } else if (name == "apf-no-closing-rate") {
        out = ControllerAblation::apf_no_closing_rate;
    } else if (name == "apf-naive") {
        out = ControllerAblation::apf_naive;
    } else {
        return false;
    }
    return true;
}

std::string_view controller_ablation_name(
    ControllerAblation ablation) noexcept {
    switch (ablation) {
    case ControllerAblation::apf_no_tangent:      return "apf-no-tangent";
    case ControllerAblation::apf_no_lookahead:    return "apf-no-lookahead";
    case ControllerAblation::apf_no_closing_rate: return "apf-no-closing-rate";
    case ControllerAblation::apf_naive:           return "apf-naive";
    case ControllerAblation::apf_full:            break;
    }
    return "apf-full";
}

std::string_view controller_ablation_names() noexcept {
    return "apf-full, apf-no-tangent, apf-no-lookahead, "
           "apf-no-closing-rate, apf-naive";
}

void apply_controller_ablation(
    SimulationConfig& config, ControllerAblation ablation) noexcept {
    const bool naive = ablation == ControllerAblation::apf_naive;
    if (naive || ablation == ControllerAblation::apf_no_tangent) {
        config.obstacle_tangent_gain = 0.0F;
    }
    if (naive || ablation == ControllerAblation::apf_no_lookahead) {
        config.obstacle_lookahead_time = 0.0F;
    }
    if (naive || ablation == ControllerAblation::apf_no_closing_rate) {
        config.drone_approach_boost = 0.0F;
        config.obstacle_approach_boost = 0.0F;
    }
}

}  // namespace drone
```

- [ ] **Step 5: Thread the ablation through `Simulation`**

In `src/sim/simulation.hpp`, add `#include "core/ablation.hpp"`, give both
constructors a trailing defaulted parameter, and expose the config:

```cpp
    explicit Simulation(
        std::size_t count,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid,
        std::uint64_t seed = 42U,
        ControllerAblation ablation = ControllerAblation::apf_full
    );
    Simulation(
        std::size_t count,
        BackendKind backend,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid,
        std::uint64_t seed = 42U,
        ControllerAblation ablation = ControllerAblation::apf_full
    );

    // The configuration actually in force, after any ablation. Both the CPU
    // controller and the CUDA facade are constructed from this one object.
    [[nodiscard]] const SimulationConfig& config() const noexcept {
        return config_;
    }
```

In `src/sim/simulation.cpp`, replace `make_config` and update both constructor
initialiser lists:

```cpp
SimulationConfig make_config(std::size_t count, ControllerAblation ablation) {
    SimulationConfig config;
    config.num_drones = count;
    apply_controller_ablation(config, ablation);
    return config;
}
```

```cpp
Simulation::Simulation(
    std::size_t count, NeighborSearch neighbor_search, std::uint64_t seed,
    ControllerAblation ablation)
    : config_(make_config(count, ablation)), seed_(seed), physics_(config_),
      controller_(config_, neighbor_search), neighbor_search_(neighbor_search),
```

and the delegating backend constructor:

```cpp
Simulation::Simulation(
    std::size_t count, BackendKind backend, NeighborSearch neighbor_search,
    std::uint64_t seed, ControllerAblation ablation)
    : Simulation(count, neighbor_search, seed, ablation) {
```

The CUDA facade is already built from `config_` at `src/sim/simulation.cpp:80`,
so no further change reaches the device path.

- [ ] **Step 6: Register the sources in `CMakeLists.txt`**

Add `src/core/ablation.cpp` next to `src/core/backend.cpp` in the `swarm_core`
source list, and `tests/test_controller_ablation.cpp` next to
`tests/test_controller_trajectory.cpp` in the `swarm_tests` source list.

- [ ] **Step 7: Run the tests to verify they pass**

```bash
cmake --build --preset dev --target swarm_tests
```

Then, from PowerShell (the MinGW test binary needs the Strawberry runtime DLLs
that a Git Bash `PATH` can shadow):

```bash
ctest --preset dev --output-on-failure -R "P4"
```

Expected: 4 tests pass.

- [ ] **Step 8: Confirm no regression and commit**

```bash
ctest --preset dev --output-on-failure
```

Expected: 229/229 (225 baseline + 4 new).

```bash
git add src/core/ablation.hpp src/core/ablation.cpp src/sim/simulation.hpp src/sim/simulation.cpp tests/test_controller_ablation.cpp CMakeLists.txt
git commit -m "feat(p4): define the APF ablations as configuration variants"
```

---

## Task 2: Two-obligation inertness proofs on the CPU controller

The design record requires each ablation to be proved both **inert** (identical
to a reference that omits the term) and **live** (different from default on the
same fixture). Without the second obligation a fixture that never exercises the
term would pass trivially.

**Files:**
- Modify: `tests/test_controller_ablation.cpp`

**Interfaces:**
- Consumes: `drone::ControllerCpu(const SimulationConfig&, NeighborSearch)`,
  `ControllerCpu::compute(const SwarmState&, VelocityCommands&, float, std::span<const float>) const`,
  `ControllerCpu::set_obstacles(std::span<const Obstacle>)`,
  `drone::Obstacle`, `drone::ObstacleType` from `src/sim/obstacles.hpp`.
- Produces: nothing consumed by later tasks.

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_controller_ablation.cpp`. Add the includes
`"sim/controller.hpp"`, `"sim/obstacles.hpp"`, `<cmath>`, `<vector>`:

```cpp
namespace {

// One drone, all-pairs, so the fixture is exactly the terms under test and
// carries no spatial-grid dependence.
drone::SwarmState single_drone_state(
    float x, float y, float z, float vx, float vy, float vz,
    float tx, float ty, float tz) {
    drone::SwarmState state;
    state.resize(1);
    state.x[0] = x;   state.y[0] = y;   state.z[0] = z;
    state.vx[0] = vx; state.vy[0] = vy; state.vz[0] = vz;
    state.target_x[0] = tx; state.target_y[0] = ty; state.target_z[0] = tz;
    state.armed[0] = 1U;
    return state;
}

drone::Obstacle sphere_at(float x, float y, float z, float radius) {
    drone::Obstacle obstacle;
    obstacle.type = drone::ObstacleType::sphere;
    obstacle.center = {x, y, z};
    obstacle.radius = radius;
    return obstacle;
}

drone::VelocityCommands command_for(
    const drone::SimulationConfig& config, const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles) {
    drone::SimulationConfig sized = config;
    sized.num_drones = state.size();
    drone::ControllerCpu controller(sized, drone::NeighborSearch::all_pairs);
    controller.set_obstacles(obstacles);
    drone::VelocityCommands output;
    output.resize(state.size());
    controller.compute(state, output, 0.02F);
    return output;
}

float command_distance(
    const drone::VelocityCommands& a, const drone::VelocityCommands& b,
    std::size_t i) {
    const float dx = a.x[i] - b.x[i];
    const float dy = a.y[i] - b.y[i];
    const float dz = a.z[i] - b.z[i];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

TEST_CASE("P4 apf-no-tangent removes exactly the tangential obstacle term",
          "[p4][ablation]") {
    // Drone 3 m outside an 8 m sphere at the origin, flying straight at it with
    // its target directly beyond. The tangential term is what steers it around.
    const std::vector<drone::Obstacle> obstacles{sphere_at(0, 0, 8, 8.0F)};
    const auto state = single_drone_state(
        -11.0F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F, 30.0F, 0.0F, 8.0F);

    drone::SimulationConfig defaults;
    drone::SimulationConfig ablated = defaults;
    drone::apply_controller_ablation(
        ablated, drone::ControllerAblation::apf_no_tangent);
    // (a) Inert: an independent reference that never adds the tangent is the
    // same configuration with the gain at zero, which is what the ablation is.
    // The reference is built here from the defaults rather than copied from the
    // ablation, so a bug in apply_controller_ablation cannot make this pass.
    drone::SimulationConfig reference = defaults;
    reference.obstacle_tangent_gain = 0.0F;

    const auto full = command_for(defaults, state, obstacles);
    const auto ablation = command_for(ablated, state, obstacles);
    const auto reference_command = command_for(reference, state, obstacles);

    REQUIRE(ablation.x[0] == reference_command.x[0]);
    REQUIRE(ablation.y[0] == reference_command.y[0]);
    REQUIRE(ablation.z[0] == reference_command.z[0]);
    // (b) Live: the fixture actually exercises the term.
    REQUIRE(command_distance(full, ablation, 0) > 0.10F);
}

TEST_CASE("P4 apf-no-lookahead removes exactly the predictive SDF sample",
          "[p4][ablation]") {
    // 5.5 m of clearance is outside the 5.0 m margin now, but 0.4 s of travel
    // at 5 m/s puts the lookahead point inside it. The default engages; the
    // ablation must not.
    const std::vector<drone::Obstacle> obstacles{sphere_at(0, 0, 8, 8.0F)};
    const auto state = single_drone_state(
        -13.5F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F, 30.0F, 0.0F, 8.0F);

    drone::SimulationConfig defaults;
    drone::SimulationConfig ablated = defaults;
    drone::apply_controller_ablation(
        ablated, drone::ControllerAblation::apf_no_lookahead);
    drone::SimulationConfig reference = defaults;
    reference.obstacle_lookahead_time = 0.0F;

    const auto full = command_for(defaults, state, obstacles);
    const auto ablation = command_for(ablated, state, obstacles);
    const auto reference_command = command_for(reference, state, obstacles);
    const auto no_obstacle = command_for(ablated, state, {});

    REQUIRE(ablation.x[0] == reference_command.x[0]);
    REQUIRE(ablation.y[0] == reference_command.y[0]);
    REQUIRE(ablation.z[0] == reference_command.z[0]);
    // (a) stronger form: with the drone outside the margin at present time, the
    // ablated command must equal the command with no obstacle at all.
    REQUIRE(ablation.x[0] == no_obstacle.x[0]);
    REQUIRE(ablation.y[0] == no_obstacle.y[0]);
    REQUIRE(ablation.z[0] == no_obstacle.z[0]);
    // (b) Live: the default did engage the obstacle here.
    REQUIRE(command_distance(full, ablation, 0) > 0.10F);
}

TEST_CASE("P4 apf-no-closing-rate removes both closing-rate boosts",
          "[p4][ablation]") {
    SECTION("inter-drone boost") {
        drone::SwarmState state;
        state.resize(2);
        state.x[0] = -1.0F; state.x[1] = 1.0F;
        state.z[0] = 8.0F;  state.z[1] = 8.0F;
        state.vx[0] = 4.0F; state.vx[1] = -4.0F;   // closing at 8 m/s
        state.target_x[0] = 40.0F; state.target_x[1] = -40.0F;
        state.target_z[0] = 8.0F;  state.target_z[1] = 8.0F;
        state.armed[0] = 1U; state.armed[1] = 1U;

        drone::SimulationConfig defaults;
        drone::SimulationConfig ablated = defaults;
        drone::apply_controller_ablation(
            ablated, drone::ControllerAblation::apf_no_closing_rate);
        drone::SimulationConfig reference = defaults;
        reference.drone_approach_boost = 0.0F;
        reference.obstacle_approach_boost = 0.0F;

        const auto full = command_for(defaults, state, {});
        const auto ablation = command_for(ablated, state, {});
        const auto reference_command = command_for(reference, state, {});

        REQUIRE(ablation.x[0] == reference_command.x[0]);
        REQUIRE(ablation.y[0] == reference_command.y[0]);
        REQUIRE(ablation.z[0] == reference_command.z[0]);
        REQUIRE(command_distance(full, ablation, 0) > 0.10F);
    }

    SECTION("obstacle boost") {
        const std::vector<drone::Obstacle> obstacles{sphere_at(0, 0, 8, 8.0F)};
        const auto state = single_drone_state(
            -10.0F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F, 30.0F, 0.0F, 8.0F);

        drone::SimulationConfig defaults;
        drone::SimulationConfig ablated = defaults;
        drone::apply_controller_ablation(
            ablated, drone::ControllerAblation::apf_no_closing_rate);
        drone::SimulationConfig reference = defaults;
        reference.drone_approach_boost = 0.0F;
        reference.obstacle_approach_boost = 0.0F;

        const auto full = command_for(defaults, state, obstacles);
        const auto ablation = command_for(ablated, state, obstacles);
        const auto reference_command = command_for(reference, state, obstacles);

        REQUIRE(ablation.x[0] == reference_command.x[0]);
        REQUIRE(ablation.z[0] == reference_command.z[0]);
        REQUIRE(command_distance(full, ablation, 0) > 0.10F);
    }
}

TEST_CASE("P4 apf-naive differs from default and from every single ablation",
          "[p4][ablation]") {
    const std::vector<drone::Obstacle> obstacles{sphere_at(0, 0, 8, 8.0F)};
    const auto state = single_drone_state(
        -11.0F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F, 30.0F, 0.0F, 8.0F);

    const auto command_with = [&](drone::ControllerAblation ablation) {
        drone::SimulationConfig config;
        drone::apply_controller_ablation(config, ablation);
        return command_for(config, state, obstacles);
    };

    const auto full = command_with(drone::ControllerAblation::apf_full);
    const auto naive = command_with(drone::ControllerAblation::apf_naive);
    REQUIRE(command_distance(full, naive, 0) > 0.10F);
    for (const auto single : {drone::ControllerAblation::apf_no_tangent,
                              drone::ControllerAblation::apf_no_lookahead,
                              drone::ControllerAblation::apf_no_closing_rate}) {
        INFO(drone::controller_ablation_name(single));
        REQUIRE(command_distance(command_with(single), naive, 0) > 0.0F);
    }
}
```

- [ ] **Step 2: Run the tests to verify they fail for the right reason**

```bash
ctest --preset dev --output-on-failure -R "P4"
```

The (a) obligations should already pass — the injection point from Task 1 is
correct. **The (b) obligations are the ones under test here.** If a `(b)`
assertion fails, the fixture does not exercise the term: adjust the *fixture
geometry* until the default and the ablation differ, and never weaken the
margin. Record in the commit message which geometry made each term live.

- [ ] **Step 3: Tune the fixtures until every obligation holds**

Only the fixture positions, velocities and targets may move. The 0.10 m/s
margin is fixed by `docs/p4-campaign-design.md` §2.2 and may not be lowered.
If a term cannot be made live, that is a finding about the controller: stop and
report it rather than deleting the obligation.

- [ ] **Step 4: Run the full matrix**

```bash
ctest --preset dev --output-on-failure
```

Expected: 233/233.

- [ ] **Step 5: Commit**

```bash
git add tests/test_controller_ablation.cpp
git commit -m "test(p4): prove each ablation is inert and that its fixture is live"
```

---

## Task 3: The same ablations on the device controller

**Files:**
- Create: `tests/test_cuda_controller_ablation.cpp`
- Modify: `CMakeLists.txt` (add to the CUDA-only test source list, beside
  `tests/test_cuda_simulation_controller.cpp`)

**Interfaces:**
- Consumes: `drone::make_cuda_simulation_backend(const SimulationConfig&, NeighborSearch)`,
  `->reset(const SwarmState&)`, `->compute_control_for_test()`,
  `->download_velocity_commands_for_test()`, `->set_obstacles(...)` — mirror
  the exact calls used in `tests/test_cuda_simulation_controller.cpp:38-63`.
- Produces: nothing consumed by later tasks.

- [ ] **Step 1: Write the failing test**

```cpp
#include "core/ablation.hpp"
#include "cuda/simulation_backend_cuda.hpp"
#include "sim/controller.hpp"
#include "sim/obstacles.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

drone::SwarmState ablation_fixture_state() {
    drone::SwarmState state;
    state.resize(2);
    state.x[0] = -11.0F; state.y[0] = 0.0F; state.z[0] = 8.0F;
    state.x[1] = -9.0F;  state.y[1] = 0.0F; state.z[1] = 8.0F;
    state.vx[0] = 5.0F;  state.vx[1] = -5.0F;
    state.target_x[0] = 30.0F; state.target_x[1] = -30.0F;
    state.target_z[0] = 8.0F;  state.target_z[1] = 8.0F;
    state.armed[0] = 1U; state.armed[1] = 1U;
    return state;
}

std::vector<drone::Obstacle> ablation_fixture_obstacles() {
    drone::Obstacle obstacle;
    obstacle.type = drone::ObstacleType::sphere;
    obstacle.center = {0.0F, 0.0F, 8.0F};
    obstacle.radius = 8.0F;
    return {obstacle};
}

// Runs one ablation on both paths and returns the CPU commands, having already
// required that the device agrees with them.
drone::VelocityCommands agree_on(drone::ControllerAblation ablation) {
    const auto state = ablation_fixture_state();
    const auto obstacles = ablation_fixture_obstacles();
    drone::SimulationConfig config;
    config.num_drones = state.size();
    drone::apply_controller_ablation(config, ablation);

    drone::ControllerCpu cpu(config, drone::NeighborSearch::all_pairs);
    cpu.set_obstacles(obstacles);
    drone::VelocityCommands expected;
    expected.resize(state.size());
    cpu.compute(state, expected, 0.02F);

    auto cuda = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::all_pairs);
    cuda->set_obstacles(obstacles);
    cuda->reset(state);
    cuda->compute_control_for_test();
    const auto actual = cuda->download_velocity_commands_for_test();
    REQUIRE(actual.size() == state.size() * 3U);
    for (std::size_t i = 0; i < state.size(); ++i) {
        INFO("ablation " << drone::controller_ablation_name(ablation)
             << " drone " << i);
        REQUIRE(std::abs(actual[i * 3U] - expected.x[i]) <= 1.0e-6F);
        REQUIRE(std::abs(actual[i * 3U + 1U] - expected.y[i]) <= 1.0e-6F);
        REQUIRE(std::abs(actual[i * 3U + 2U] - expected.z[i]) <= 1.0e-6F);
    }
    return expected;
}

float separation(
    const drone::VelocityCommands& a, const drone::VelocityCommands& b) {
    const float dx = a.x[0] - b.x[0];
    const float dy = a.y[0] - b.y[0];
    const float dz = a.z[0] - b.z[0];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

TEST_CASE("P4 every ablation applies identically on CPU and CUDA",
          "[p4][cuda][ablation]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");

    const auto full = agree_on(drone::ControllerAblation::apf_full);
    // Each ablation must both agree across backends and move the command,
    // otherwise agreement would be vacuous.
    for (const auto ablation : {drone::ControllerAblation::apf_no_tangent,
                                drone::ControllerAblation::apf_no_lookahead,
                                drone::ControllerAblation::apf_no_closing_rate,
                                drone::ControllerAblation::apf_naive}) {
        INFO(drone::controller_ablation_name(ablation));
        REQUIRE(separation(full, agree_on(ablation)) > 0.10F);
    }
}
```

- [ ] **Step 2: Run to verify it fails**

```bash
cmake --build --preset windows-cuda --config Release --target swarm_tests
ctest --preset windows-cuda --output-on-failure -R "P4 every ablation"
```

Expected before the CMake edit: the test does not exist.

- [ ] **Step 3: Register the test in `CMakeLists.txt`**

Add `tests/test_cuda_controller_ablation.cpp` to the same source list that
holds `tests/test_cuda_simulation_controller.cpp`.

- [ ] **Step 4: Run to verify it passes**

```bash
ctest --preset windows-cuda --output-on-failure -R "P4"
```

If the device disagrees with the CPU on any ablation, the design claim in
`docs/p4-campaign-design.md` §2.1 is false. **Stop and report**; do not adjust
the tolerance and do not edit the kernel without asking.

- [ ] **Step 5: Run both matrices and commit**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

Expected: `dev` 233/233, `windows-cuda` 266/266.

```bash
git add tests/test_cuda_controller_ablation.cpp CMakeLists.txt
git commit -m "test(p4): confirm every ablation reaches the device controller"
```

---

## Task 4: `--controller` on the CLI, the parity harness, and the run manifest

**Files:**
- Modify: `src/app/options.hpp`, `src/app/options.cpp`, `src/app/main.cpp`
- Modify: `src/app/run_metadata.hpp`, `src/app/run_metadata.cpp`
- Modify: `src/app/p3_parity_main.cpp`
- Modify: `tests/test_options.cpp`

**Interfaces:**
- Consumes: `drone::parse_controller_ablation`, `drone::controller_ablation_name`,
  `drone::controller_ablation_names` from Task 1.
- Produces:
  - `drone::RunnerOptions::controller` of type `ControllerAblation`, default
    `apf_full`.
  - `drone::RunMetadata::controller` of type `std::string`, written as
    `configuration.controller` in the `p2-metadata-v1` sidecar.
  - `p3-parity-acceptance --controller NAME`, recorded as `controller` in the
    `p3-parity-metadata-v1` manifest.

- [ ] **Step 1: Write the failing CLI tests**

Append to `tests/test_options.cpp`:

```cpp
TEST_CASE("runner accepts the P4 controller axis", "[p4][cli]") {
    const char* argv[] = {
        "drone-sim", "--controller", "apf-no-tangent", "--drones", "100"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.controller == drone::ControllerAblation::apf_no_tangent);
}

TEST_CASE("runner defaults the controller axis to the full APF controller",
          "[p4][cli]") {
    const char* argv[] = {"drone-sim", "--drones", "100"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.controller == drone::ControllerAblation::apf_full);
}

TEST_CASE("runner rejects an unknown controller", "[p4][cli]") {
    const char* orca[] = {"drone-sim", "--controller", "orca"};
    REQUIRE_THROWS_AS(drone::parse_options(3, orca), std::invalid_argument);
    const char* missing[] = {"drone-sim", "--controller"};
    REQUIRE_THROWS_AS(drone::parse_options(2, missing), std::invalid_argument);
}
```

- [ ] **Step 2: Run to verify it fails**

```bash
ctest --preset dev --output-on-failure -R "P4 .*controller|controller axis"
```

Expected: compile failure, `RunnerOptions` has no member `controller`.

- [ ] **Step 3: Add the option**

In `src/app/options.hpp`, add `#include "core/ablation.hpp"` and the field:

```cpp
    ControllerAblation controller = ControllerAblation::apf_full;
```

In `src/app/options.cpp`, add a branch beside `--scenario`:

```cpp
        } else if (arg == "--controller") {
            const auto value = require_value(i, argc, argv);
            if (!parse_controller_ablation(value, options.controller)) {
                throw std::invalid_argument(
                    "--controller must be one of: " +
                    std::string(controller_ablation_names()));
            }
```

and a usage line beside `--scenario`:

```cpp
        "  --controller NAME          APF ablation: apf-full, apf-no-tangent,\n"
        "                             apf-no-lookahead, apf-no-closing-rate,\n"
        "                             apf-naive (ablations of one APF family,\n"
        "                             not separate algorithms)\n"
```

- [ ] **Step 4: Pass it to `Simulation` in `src/app/main.cpp`**

At the `Simulation` construction (`src/app/main.cpp:132-134`):

```cpp
            drone::Simulation simulation(
                options.drones, backend_kind, options.neighbor_search,
                options.seed, options.controller);
```

Also extend the startup line so a run's stdout log names its controller:

```cpp
                  << " controller=" << drone::controller_ablation_name(options.controller)
```

- [ ] **Step 5: Record it in the manifest**

In `src/app/run_metadata.hpp`, add to `RunMetadata`:

```cpp
    std::string controller = "apf-full";
```

In `src/app/run_metadata.cpp`, set it in `collect_run_metadata` from
`controller_ablation_name(options.controller)`, and emit it inside the
`configuration` object next to `"neighbor_search"`. **Do not bump the schema
version:** `p2-metadata-v1` consumers use key lookup, and
`paper/tools/aggregate_metrics.py` checks `schema` for equality, so an additive
key is compatible. Confirm this in Step 8.

- [ ] **Step 6: Add `--controller` to the parity harness**

In `src/app/p3_parity_main.cpp`, add `#include "core/ablation.hpp"`, a field
`drone::ControllerAblation controller = drone::ControllerAblation::apf_full;`
to the local `Options`, a parse branch:

```cpp
        } else if (argument == "--controller") {
            if (!drone::parse_controller_ablation(
                    require_value(i, argc, argv), options.controller)) {
                usage_error("--controller must be one of: " +
                            std::string(drone::controller_ablation_names()));
            }
            ++i;
```

pass it to both simulations:

```cpp
        drone::Simulation cpu(
            options.drones, drone::BackendKind::cpu_parallel,
            drone::NeighborSearch::spatial_grid, options.seed,
            options.controller);
        drone::Simulation cuda(
            options.drones, drone::BackendKind::cuda,
            drone::NeighborSearch::spatial_grid, options.seed,
            options.controller);
```

and add `"controller": "<name>"` to the emitted manifest beside the existing
floating-point-flag fields. Extend the usage string with `--controller NAME`.

**The permitted-cell table and every tolerance stay exactly as they are.**

- [ ] **Step 7: Run the tests**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

Expected: `dev` 236/236, `windows-cuda` 269/269.

- [ ] **Step 8: Verify the manifest is still readable by the P2 aggregator**

```bash
python paper/tools/test_aggregate_metrics.py
```

Expected: OK. Then confirm the existing P2 sample still aggregates unchanged:

```bash
python paper/tools/aggregate_metrics.py --index docs/evidence/p2-sample/index.csv --output "$TMPDIR/p2-check.csv" && git diff --no-index --stat docs/evidence/p2-sample/aggregate.csv "$TMPDIR/p2-check.csv"
```

Expected: no differences. If there are any, stop — P2 evidence must not move.

- [ ] **Step 9: Commit**

```bash
git add src/app tests/test_options.cpp
git commit -m "feat(p4): carry the controller axis from the CLI to both backends"
```

---

## Task 5: `--formation-spacing`, the density axis

Density is a property of the formation, not of N — see
`docs/p4-campaign-design.md` §3. Without a pinned spacing every ablation cell
at N ≥ 1,000 is a null result.

**Files:**
- Modify: `src/app/options.hpp`, `src/app/options.cpp`, `src/app/main.cpp`
- Modify: `src/sim/simulation.hpp`, `src/sim/simulation.cpp`
- Modify: `src/sim/subset_control.cpp:158-166`, `src/sim/formations.cpp:10-21`
- Modify: `src/app/run_metadata.hpp`, `src/app/run_metadata.cpp`
- Modify: `tests/test_options.cpp`, `tests/test_controller_ablation.cpp`

**Interfaces:**
- Produces:
  - `drone::RunnerOptions::formation_spacing` of type `float`, default `0.0F`
    meaning "automatic, as shipped".
  - `void drone::Simulation::set_formation_spacing_override(float) noexcept`
    and `[[nodiscard]] float drone::Simulation::formation_spacing_override() const noexcept`.
  - `drone::RunMetadata::formation_spacing` of type `std::string`, written as
    `configuration.formation_spacing`, the literal `automatic` when unset.

- [ ] **Step 1: Write the failing tests**

In `tests/test_options.cpp`:

```cpp
TEST_CASE("runner accepts the P4 density axis", "[p4][cli]") {
    const char* argv[] = {"drone-sim", "--formation-spacing", "6.0"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.formation_spacing == 6.0F);
}

TEST_CASE("runner rejects a non-positive formation spacing", "[p4][cli]") {
    const char* zero[] = {"drone-sim", "--formation-spacing", "0"};
    REQUIRE_THROWS_AS(drone::parse_options(3, zero), std::invalid_argument);
    const char* negative[] = {"drone-sim", "--formation-spacing", "-1"};
    REQUIRE_THROWS_AS(drone::parse_options(3, negative), std::invalid_argument);
}
```

In `tests/test_controller_ablation.cpp`, the behavioural test that proves the
override actually pins the geometry — and that the shipped default really does
grow with N, which is the finding the whole density axis rests on:

```cpp
TEST_CASE("P4 formation spacing override pins swarm extent across N",
          "[p4][density]") {
    const auto extent_of = [](std::size_t count, float spacing) {
        drone::Simulation simulation(count);
        simulation.set_formation_spacing_override(spacing);
        simulation.reset();
        simulation.takeoff(8.0F);
        simulation.formation_grid();
        const auto& state = simulation.state();
        float minimum = state.target_x[0];
        float maximum = state.target_x[0];
        for (std::size_t i = 0; i < count; ++i) {
            minimum = std::min(minimum, state.target_x[i]);
            maximum = std::max(maximum, state.target_x[i]);
        }
        return maximum - minimum;
    };

    // Pinned at 6 m, extent grows only as sqrt(N): 10 columns vs 32 columns.
    const float pinned_100 = extent_of(100, 6.0F);
    const float pinned_1000 = extent_of(1000, 6.0F);
    REQUIRE(pinned_100 == Catch::Approx(54.0F).margin(0.5F));
    REQUIRE(pinned_1000 == Catch::Approx(186.0F).margin(1.0F));

    // Shipped default grows linearly in N, which is why the override exists.
    const float automatic_100 = extent_of(100, 0.0F);
    const float automatic_1000 = extent_of(1000, 0.0F);
    REQUIRE(automatic_100 > pinned_100 * 2.0F);
    REQUIRE(automatic_1000 > pinned_1000 * 10.0F);
}
```

Add `#include <catch2/catch_approx.hpp>` and `<algorithm>` to that test file.

The expected values are the grid arithmetic, not measurements:
`columns = ceil(sqrt(N))` and extent `= (columns - 1) * spacing`, so
`N=100 -> 9 * 6 = 54` m and `N=1000 -> 31 * 6 = 186` m. If `formation_grid`
installs a transition rather than writing `target_x` immediately, step the
simulation until `transition_phase()` is `none` before reading the targets —
adjust *how the extent is observed*, never the expected values.

- [ ] **Step 2: Run to verify it fails**

```bash
ctest --preset dev --output-on-failure -R "P4 formation spacing|density axis"
```

Expected: compile failure — no `set_formation_spacing_override`.

- [ ] **Step 3: Add the override to `Simulation`**

In `src/sim/simulation.hpp`, in the public section:

```cpp
    // P4 density axis. 0 keeps the shipped automatic spacing, which grows
    // linearly with N (see docs/p4-campaign-design.md section 3). A positive
    // value pins the spacing so nearest-neighbour distance is scale-invariant.
    void set_formation_spacing_override(float spacing) noexcept {
        formation_spacing_override_ = spacing > 0.0F ? spacing : 0.0F;
    }
    [[nodiscard]] float formation_spacing_override() const noexcept {
        return formation_spacing_override_;
    }
```

and in the private section:

```cpp
    float formation_spacing_override_ = 0.0F;
```

- [ ] **Step 4: Honour the override at both spacing sites**

In `src/sim/formations.cpp:16`, replace the `if (spacing <= 0.0F)` guard body's
entry condition so the override wins before the automatic formula:

```cpp
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        const float extra = std::max(
            0.0F, static_cast<float>(config_.num_drones) - 25.0F
        ) * 0.06F;
        spacing = std::round(
            (config_.avoidance_radius * 1.5F + extra) * 120.0F
        ) / 100.0F;
    }
```

Apply the identical two-line prefix in `src/sim/subset_control.cpp:159` inside
the `FormationKind::grid` branch, and to the `v`, `column`, `arrow` and `rings`
branches wherever the same `spacing <= 0.0F` automatic formula appears. **Do
not touch `formation_circle`:** its parameter is a radius, not a spacing, and
`orbit` is not in the approved matrix.

An explicit non-zero `parameter` from a caller still wins over the override —
the override only replaces the *automatic* value, so no existing scripted
behaviour changes.

- [ ] **Step 5: Add the CLI option**

In `src/app/options.hpp`:

```cpp
    float formation_spacing = 0.0F;
```

In `src/app/options.cpp`, beside `--metrics-period`:

```cpp
        } else if (arg == "--formation-spacing") {
            options.formation_spacing = static_cast<float>(
                parse_positive_duration(require_value(i, argc, argv), arg));
```

`parse_positive_duration` already rejects zero, negatives and non-finite values
with the right message; reuse it rather than adding a parallel parser. Add the
usage line:

```cpp
        "  --formation-spacing S      Pin formation spacing in metres;\n"
        "                             default 0 keeps the automatic spacing\n"
```

In `src/app/main.cpp`, immediately after constructing the `Simulation` and
before `simulation.reset()`:

```cpp
            simulation.set_formation_spacing_override(options.formation_spacing);
```

- [ ] **Step 6: Record it in the manifest**

Add `std::string formation_spacing = "automatic";` to `RunMetadata`, set it in
`collect_run_metadata` to the literal `automatic` when
`options.formation_spacing <= 0.0F` and otherwise to the value, and emit it in
the `configuration` object.

- [ ] **Step 7: Run the tests**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

Expected: `dev` 239/239, `windows-cuda` 272/272. The golden-trace and
seed-42 tests must still pass unchanged — they never set an override, so the
automatic path is untouched.

- [ ] **Step 8: Commit**

```bash
git add src/app src/sim tests/test_options.cpp tests/test_controller_ablation.cpp
git commit -m "feat(p4): add the formation-spacing density axis"
```

---

## Task 6: Campaign runner — axes, immutability, no-loop, timeouts

**Files:**
- Modify: `scripts/run_experiments.ps1`
- Create: `tests/check_p4_runner.cmake`
- Modify: `CMakeLists.txt` (register `p4_runner_guards`)

**Interfaces:**
- Produces: `scripts/run_experiments.ps1` gains
  `-Controllers string[]`, `-FormationSpacing double`, `-RunTimeoutSeconds double`,
  `-Block string`; the index gains the columns `controller`, `formation_spacing`,
  `block`, `wall_seconds`, `attempted_utc`; and `raw-manifest.csv` is written
  beside `index.csv` with `path,sha256,bytes,rows`.
- Consumes: `drone-sim --controller`, `--formation-spacing`,
  `--scenario-no-loop` from Tasks 4 and 5.

- [ ] **Step 1: Write the failing guard test**

Create `tests/check_p4_runner.cmake`, modelled on the existing
`tests/check_p2_runner.cmake`. It must assert four properties, each of which is
a rule from the design record:

```cmake
# P4 runner guards. Each case pins a rule from docs/p4-campaign-design.md that
# a silent regression would invalidate an entire campaign block.
#
#  1. Every issued command line contains --scenario-no-loop, without which
#     completion_time is never set and criterion S1 can never be satisfied.
#  2. A second run over an existing raw directory fails and does not rewrite it.
#  3. The controller and formation_spacing axes reach the index columns.
#  4. raw-manifest.csv lists a SHA-256 for every metrics.csv the run produced.
```

Drive it with the real `drone-sim` at `--drones 3 --sim-duration 0.10`, exactly
as `check_p2_runner.cmake` does, so the guard costs under a second.

- [ ] **Step 2: Register it and run to verify it fails**

Add to `CMakeLists.txt` beside `p2_deterministic_runner`:

```cmake
    add_test(
        NAME p4_runner_guards
        COMMAND "${CMAKE_COMMAND}"
            -DDRONE_SIM=$<TARGET_FILE:drone-sim>
            -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
            -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p4_runner.cmake"
    )
    set_tests_properties(
        p4_runner_guards PROPERTIES LABELS "p4;experiment;integration"
    )
```

```bash
ctest --preset dev --output-on-failure -R p4_runner_guards
```

Expected: FAIL — no `--scenario-no-loop`, no immutability guard, no new columns.

- [ ] **Step 3: Extend `scripts/run_experiments.ps1`**

Add the parameters:

```powershell
    [string[]]$Controllers = @("apf-full"),
    [double]$FormationSpacing = 0.0,
    [double]$RunTimeoutSeconds = 0.0,
    [string]$Block = "adhoc",
```

Validate them next to the existing dimension checks:

```powershell
$validControllers = @("apf-full", "apf-no-tangent", "apf-no-lookahead",
                      "apf-no-closing-rate", "apf-naive")
if ($Controllers.Count -eq 0) {
    throw "Every matrix dimension must contain at least one value"
}
foreach ($controller in $Controllers) {
    if ($validControllers -notcontains $controller) {
        throw "Unknown controller: $controller"
    }
}
if (-not (Test-Finite $FormationSpacing) -or $FormationSpacing -lt 0.0) {
    throw "FormationSpacing must be finite and non-negative"
}
```

Wrap the controller loop outermost so a halt leaves whole controllers complete,
and extend the cell id so no two cells collide:

```powershell
foreach ($controller in $Controllers) {
foreach ($backend in $Backends) {
    foreach ($count in $DroneCounts) {
        foreach ($scenario in $Scenarios) {
            foreach ($seed in $Seeds) {
                $densityToken = if ($FormationSpacing -gt 0.0) {
                    "s" + $FormationSpacing.ToString("R", $culture)
                } else { "auto" }
                $cellId = "controller-$(Convert-ToRunToken $controller)" +
                    "_backend-$(Convert-ToRunToken $backend)_n-$count" +
                    "_scenario-$(Convert-ToRunToken $scenario)" +
                    "_density-$(Convert-ToRunToken $densityToken)_seed-$seed"
```

**Immutability**, before the run directory is created — this is the guard
`scripts/p3_acceptance.ps1` already implements, and it is why raw evidence
cannot be silently replaced:

```powershell
                $runDirectory = Join-Path $root $cellId
                $metricsPath = Join-Path $runDirectory "metrics.csv"
                if (Test-Path -LiteralPath $metricsPath -PathType Leaf) {
                    throw ("raw evidence already exists and is immutable: " +
                           $metricsPath)
                }
                [void](New-Item -ItemType Directory -Force -Path $runDirectory)
```

**Arguments**, with the two new axes and the mandatory no-loop flag:

```powershell
                $arguments = @(
                    "--backend", $backend,
                    "--headless",
                    "--controller", $controller,
                    "--drones", $count.ToString($culture),
                    "--sim-duration", $SimDuration.ToString("R", $culture),
                    "--metrics", $metricsPath,
                    "--metadata", $manifestPath,
                    "--metrics-period", $MetricsPeriod.ToString("R", $culture),
                    "--seed", $seed.ToString($culture),
                    "--scenario", $scenario,
                    "--scenario-no-loop",
                    "--no-websocket"
                )
                if ($FormationSpacing -gt 0.0) {
                    $arguments += @("--formation-spacing",
                                    $FormationSpacing.ToString("R", $culture))
                }
                if ($NeighborSearch -eq "all-pairs") {
                    $arguments += "--all-pairs"
                }
```

**Timeout and wall time.** `& $exe` cannot be bounded, so use `Start-Process`
and record the elapsed time, which is also the Block D telemetry measurement:

```powershell
                $attemptedUtc = [DateTime]::UtcNow.ToString("o")
                $stopwatch = [System.Diagnostics.Stopwatch]::StartNew()
                $process = Start-Process -FilePath $executablePath `
                    -ArgumentList $arguments -PassThru -NoNewWindow `
                    -RedirectStandardOutput $stdoutPath `
                    -RedirectStandardError $stderrPath
                $timedOut = $false
                if ($RunTimeoutSeconds -gt 0.0) {
                    if (-not $process.WaitForExit(
                            [int][Math]::Ceiling($RunTimeoutSeconds * 1000.0))) {
                        $timedOut = $true
                        try { $process.Kill($true) } catch { }
                        $process.WaitForExit()
                    }
                } else {
                    $process.WaitForExit()
                }
                $stopwatch.Stop()
                $exitCode = if ($timedOut) { -1 } else { $process.ExitCode }
                $wallSeconds = $stopwatch.Elapsed.TotalSeconds
```

Set `$status` to `timeout` when `$timedOut`, and add
`controller`, `formation_spacing`, `block`, `wall_seconds`, `attempted_utc` to
the emitted row. Keep every existing column and its meaning.

**Raw manifest**, written after the loops, next to `index.csv`:

```powershell
$manifestRows = New-Object System.Collections.Generic.List[object]
foreach ($row in $rows) {
    if (-not (Test-Path -LiteralPath $row.metrics_path -PathType Leaf)) { continue }
    $digest = (Get-FileHash -Algorithm SHA256 -LiteralPath $row.metrics_path).Hash
    $info = Get-Item -LiteralPath $row.metrics_path
    $lineCount = 0
    foreach ($line in [System.IO.File]::ReadLines($row.metrics_path)) { $lineCount++ }
    $manifestRows.Add([pscustomobject][ordered]@{
        path = $row.metrics_path
        sha256 = $digest
        bytes = $info.Length
        rows = [Math]::Max(0, $lineCount - 1)
    })
}
Write-Utf8Csv (Join-Path $root "raw-manifest.csv") $manifestRows.ToArray()
```

`Write-Utf8Csv` already emits LF after commit `5b9834d`; do not reintroduce
`WriteAllLines`.

- [ ] **Step 4: Establish the commit policy for raw data**

Design record §8.1 budgets the raw set at about 490 MB, which does not belong
in the git history, while every manifest, sidecar and summary does. Create
`docs/evidence/p4-raw/.gitignore`:

```gitignore
# The raw campaign CSVs are ~490 MB and are deposited with the release rather
# than committed (docs/p4-campaign-design.md section 8.1). Everything needed to
# verify them IS committed: raw-manifest.csv carries a SHA-256, byte count and
# row count for every file below, index.csv carries every cell and its status,
# and each run keeps its p2-metadata-v1 sidecar with the exact command line,
# commit and hardware manifest.
#
# stdout.log is per-run banner output and is reproducible from the sidecar.
# stderr.log is NOT ignored: it is the evidence for every failed and timed-out
# cell, and rule 4 requires failures to appear in the record.
**/metrics.csv
**/stdout.log
```

Verify the ignore does not hide anything the record needs:

```bash
git check-ignore -v docs/evidence/p4-raw/block-e/apf-naive/parity.csv
```

Expected: no match — Block E writes `parity.csv`, not `metrics.csv`, so the
parity evidence is committed in full.

- [ ] **Step 5: Run the guard test**

```bash
ctest --preset dev --output-on-failure -R p4_runner_guards
```

Expected: PASS.

- [ ] **Step 6: Confirm the P2 acceptance path still works**

```bash
ctest --preset dev --output-on-failure -R "p2_"
```

Expected: PASS. The new parameters all default to the previous behaviour except
`--scenario-no-loop`, which is now always passed; if `check_p2_runner.cmake`
asserts an exact command line, update that assertion and say so in the commit
message.

- [ ] **Step 7: Run both matrices and commit**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

```bash
git add scripts/run_experiments.ps1 tests/check_p4_runner.cmake docs/evidence/p4-raw/.gitignore CMakeLists.txt
git commit -m "feat(p4): add campaign axes, raw immutability and timeouts to the runner"
```

---

## Task 7: Block orchestrator and the ablation parity gate

**Files:**
- Create: `scripts/p4_ablation_parity.ps1`
- Create: `scripts/p4_campaign.ps1`
- Modify: `CMakeLists.txt` (register `p4_campaign_orchestration`, Windows-only,
  beside `p3_acceptance_orchestration`)
- Create: `tests/check_p4_campaign.cmake`

**Interfaces:**
- Produces:
  - `scripts/p4_ablation_parity.ps1 -Preset <name> -OutputRoot docs/evidence/p4-raw/block-e`
    running the four non-default ablations at N=100/H=60 s/seed 42.
  - `scripts/p4_campaign.ps1 -Preset <name> -Block <E|0|A|B|C|D> [-ContinueExpensive]`
    dispatching to `run_experiments.ps1` with the design record's seeds and
    horizons.
- Consumes: `p3-parity-acceptance --controller` from Task 4;
  `run_experiments.ps1` parameters from Task 6.

- [ ] **Step 1: Write the failing orchestration test**

Create `tests/check_p4_campaign.cmake`, modelled on the existing
`tests/check_p3_cuda_runner.cmake`, driving `p4_campaign.ps1` with `.cmd` fakes
in place of the real executables. It must assert:

```cmake
#  1. Block B without -ContinueExpensive is refused and nothing is written.
#  2. Block E halting NO-GO stops the campaign; later blocks are not attempted.
#  3. Every dispatched run_experiments.ps1 invocation carries the design
#     record's seed list (1001..1030 stochastic, 1001..1010 for ten repeats)
#     and never seed 42.
#  4. Re-running a completed block is refused rather than overwriting it.
```

- [ ] **Step 2: Run to verify it fails**

```bash
ctest --preset dev --output-on-failure -R p4_campaign_orchestration
```

Expected: FAIL — the scripts do not exist.

- [ ] **Step 3: Write `scripts/p4_ablation_parity.ps1`**

It is deliberately a near-copy of the guard structure in
`scripts/p3_acceptance.ps1`, not a new mechanism:

```powershell
# P4 Block E: CPU/CUDA parity for every non-default ablation.
#
# P3's gates ran with the default configuration only. An ablation that applied
# on CPU but not on CUDA would make every CUDA ablation cell in Blocks B and C
# wrong and undetectable. This runs all four single- and multi-knob ablations
# at the P3 N=100 cell against the UNCHANGED P3 bounds. No tolerance here is
# new, and none may be edited.

[CmdletBinding()]
param(
    [string]$Preset = "windows-cuda",
    [string]$OutputRoot = "docs/evidence/p4-raw/block-e",
    [string]$AcceptanceCommand = ""
)

$ErrorActionPreference = "Stop"
$ablations = @("apf-no-tangent", "apf-no-lookahead",
               "apf-no-closing-rate", "apf-naive")
```

For each ablation, refuse to overwrite an existing `parity.csv`, run
`p3-parity-acceptance --drones 100 --horizon 60 --seed 42 --scenario patrol
--controller <name> --csv ... --metadata ...`, and stop with
`P4 BLOCK E: NO-GO -- <ablation> cell did not pass` on any non-zero exit. End
with `P4 BLOCK E: all ablation parity cells green`.

- [ ] **Step 4: Write `scripts/p4_campaign.ps1`**

Encode the design record's blocks as data at the top of the file, so the
schedule is readable in one place and cannot drift from §5.3:

```powershell
$stochasticSeeds = 1001..1030
$repeatSeeds     = 1001..1010
$allN            = @(100, 500, 1000, 2000, 5000, 10000)
$ablations       = @("apf-full", "apf-no-tangent", "apf-no-lookahead",
                     "apf-no-closing-rate", "apf-naive")
$primaryHorizon  = 220.0     # 11,000 ticks; see design record section 4.1
$denseSpacing    = 6.0       # equals avoidance_radius
```

Blocks:

| `-Block` | Dispatch |
|---|---|
| `E` | `p4_ablation_parity.ps1` |
| `0` | `apf-full`, all N, both backends, seed 1001, patrol, dense |
| `A` | `apf-full`, all N, `cpu`, `$repeatSeeds`, patrol, dense |
| `B` | `$ablations`, all N, `gpu`, `$stochasticSeeds`, patrol **and** survey, dense |
| `C` | `$ablations`, all N, `gpu`, `$stochasticSeeds`, patrol, automatic spacing |
| `D` | `swarm-benchmark` sweeps plus telemetry on/off at `--scenario none`, H=20 s |

Guards, each one enforcing a rule from §9.4:

```powershell
# Blocks A, B, C and D are the expensive ones. They are never reached
# implicitly: the design record budgets 12.6 h across them and requires the
# calibration probe to have passed first.
$expensive = @("A", "B", "C", "D")
if ($expensive -contains $Block -and -not $ContinueExpensive) {
    Stop-NoGo ("block $Block is budgeted at " +
               "$($budget[$Block]) h; pass -ContinueExpensive to run it")
}
if (Test-Path -LiteralPath (Join-Path $blockRoot "index.csv") -PathType Leaf) {
    Stop-NoGo "block $Block has already been recorded and is immutable"
}
foreach ($seed in $seeds) {
    if ($seed -eq 42) {
        Stop-NoGo ("seed 42 uses a different initialization law and is " +
                   "excluded from every stochastic sample")
    }
}
```

Per-run timeout, from §9.4 — eight times the modelled cost, floor 60 s:

```powershell
function Get-ModelledRunSeconds([string]$Backend, [int]$Count, [double]$Horizon) {
    $ticks = $Horizon / 0.02
    $msPerTick = if ($Backend -eq "cpu") { 0.30 + 0.00135 * $Count }
                 else { 0.38 + 0.000066 * $Count }
    $overhead = if ($Backend -eq "cpu") { 1.05 } else { 1.15 }
    return ($ticks * $msPerTick / 1000.0) * $overhead + 2.0
}
$timeout = [Math]::Max(60.0, 8.0 * (Get-ModelledRunSeconds $backend $maxN $horizon))
```

- [ ] **Step 5: Register the orchestration test and run it**

```cmake
    if(DRONE_POWERSHELL_EXECUTABLE AND CMAKE_HOST_WIN32)
        add_test(
            NAME p4_campaign_orchestration
            COMMAND "${CMAKE_COMMAND}"
                -DPOWERSHELL=${DRONE_POWERSHELL_EXECUTABLE}
                -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p4_campaign.cmake"
        )
        set_tests_properties(
            p4_campaign_orchestration PROPERTIES LABELS "p4;experiment;integration"
        )
    endif()
```

```bash
ctest --preset dev --output-on-failure -R p4_campaign_orchestration
```

Expected: PASS.

- [ ] **Step 6: Run both matrices and commit**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

```bash
git add scripts/p4_ablation_parity.ps1 scripts/p4_campaign.ps1 tests/check_p4_campaign.cmake CMakeLists.txt
git commit -m "feat(p4): stage the campaign blocks behind an explicit budget gate"
```

---

## Task 8: Aggregator — new axes and the Student-t interval

**Files:**
- Modify: `paper/tools/aggregate_metrics.py`
- Modify: `paper/tools/test_aggregate_metrics.py`

**Interfaces:**
- Produces: `aggregate_metrics.py` groups by
  `(controller, backend, drone_count, scenario, neighbor_search, formation_spacing)`,
  adds the output columns `controller`, `formation_spacing`, `group_ci95_t`,
  and keeps every existing column and value unchanged.
- Consumes: `index.csv` from Task 6.

**Compatibility rule:** the existing `group_ci95` column keeps its
normal-approximation definition (`1.96 · s/√n`), because
`docs/evidence/p2-sample/aggregate.csv` is recorded evidence and must remain
reproducible. The design record's Student-t interval is added **beside** it as
`group_ci95_t`, and the P4 tables cite that column. Both definitions are stated
in the evidence record.

- [ ] **Step 1: Write the failing tests**

Add to `paper/tools/test_aggregate_metrics.py`:

```python
class P4Axes(unittest.TestCase):
    def test_controller_and_density_separate_groups(self):
        # Two runs identical except for controller must not pool into one group.
        root = Path(self.tmp)
        index = _write_index(root, [
            _row(run_id="a", controller="apf-full", formation_spacing="6.0"),
            _row(run_id="b", controller="apf-naive", formation_spacing="6.0"),
        ])
        output = root / "aggregate.csv"
        aggregate_metrics.aggregate(index, output)
        groups = [r for r in _read(output) if r["record_type"] == "group"]
        counts = {r["controller"] for r in groups}
        self.assertEqual(counts, {"apf-full", "apf-naive"})
        for row in groups:
            self.assertEqual(row["group_count"], "1")

    def test_student_t_interval_matches_a_hand_calculation(self):
        # x = [1, 2, 3, 4]: mean 2.5, s = 1.2909944487358056,
        # t(0.975, 3) = 3.182446305284263, so the half-width is
        # 3.182446305284263 * 1.2909944487358056 / 2 = 2.0542194...
        self.assertAlmostEqual(
            aggregate_metrics.student_t_half_width([1.0, 2.0, 3.0, 4.0]),
            2.054219421891, places=9)
        # n = 1 has no interval.
        self.assertEqual(
            aggregate_metrics.student_t_half_width([1.0]), "unavailable")

    def test_p2_sample_aggregate_is_unchanged(self):
        # The recorded P2 evidence must reproduce byte-for-byte on the columns
        # it already had, so adding P4 axes cannot invalidate it.
        recorded = Path(__file__).resolve().parents[1] / \
            "docs" / "evidence" / "p2-sample" / "aggregate.csv"
        ...
```

Implement `_write_index`, `_row` and `_read` as small local helpers following
the existing file's style, and complete `test_p2_sample_aggregate_is_unchanged`
by re-aggregating `docs/evidence/p2-sample/index.csv` into a temporary file and
comparing every column that exists in the recorded file.

- [ ] **Step 2: Run to verify it fails**

```bash
python paper/tools/test_aggregate_metrics.py
```

Expected: FAIL — no `student_t_half_width`, groups pooled across controllers.

- [ ] **Step 3: Add a standard-library Student-t quantile**

SciPy is not available on this machine, so the 0.975 quantile is computed
directly. Add to `paper/tools/aggregate_metrics.py`:

```python
def student_t_quantile_975(degrees_of_freedom: int) -> float:
    """Two-sided 95% Student-t critical value.

    Computed from the incomplete beta function by bisection rather than from a
    table, so every degrees-of-freedom value the campaign uses is exact to
    double precision without a SciPy dependency. Verified in the tests against
    published values at df = 1, 3, 9, 29 and 100.
    """
    if degrees_of_freedom < 1:
        raise ValueError("degrees of freedom must be at least 1")

    def two_sided_tail(t: float) -> float:
        # P(|T| > t) for a t distribution with `degrees_of_freedom` df.
        x = degrees_of_freedom / (degrees_of_freedom + t * t)
        return _incomplete_beta(0.5 * degrees_of_freedom, 0.5, x)

    low, high = 0.0, 1000.0
    for _ in range(200):
        middle = 0.5 * (low + high)
        if two_sided_tail(middle) > 0.05:
            low = middle
        else:
            high = middle
    return 0.5 * (low + high)


def student_t_half_width(values):
    """Half-width of the two-sided 95% CI on the mean, or "unavailable"."""
    count = len(values)
    if count < 2:
        return "unavailable"
    stddev = statistics.stdev(values)
    return (student_t_quantile_975(count - 1) * stddev / math.sqrt(count))
```

with `_incomplete_beta` implemented as the standard continued-fraction
regularised incomplete beta (Lentz's algorithm), using `math.lgamma`. Pin it in
the tests against `I_x(a, b)` values computed by hand at
`(a, b, x) = (0.5, 0.5, 0.5)` → `0.5` and `(1.0, 1.0, 0.25)` → `0.25`.

- [ ] **Step 4: Extend the grouping key and the output fields**

```python
    # Controller and formation spacing are P4 axes. An index that predates them
    # is read as the single shipped level, so P2 evidence aggregates unchanged.
    controller = index_row.get("controller", "apf-full")
    formation_spacing = index_row.get("formation_spacing", "automatic")
```

Add both to `base`, add `"controller"`, `"formation_spacing"` and
`"group_ci95_t"` to `OUTPUT_FIELDS`, and extend the group key tuple:

```python
    groups: dict[tuple[str, str, str, str, str, str, str], list[float]] = defaultdict(list)
```

Keep `ci95` exactly as it is and add beside it:

```python
            ci95_t = student_t_half_width(samples)
```

- [ ] **Step 5: Run to verify it passes**

```bash
python paper/tools/test_aggregate_metrics.py
```

Expected: OK.

- [ ] **Step 6: Confirm the recorded P2 aggregate is untouched**

```bash
git status --short docs/evidence/
```

Expected: empty. The aggregator writes only where it is told; recorded evidence
must not have moved.

- [ ] **Step 7: Run both matrices and commit**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

```bash
git add paper/tools/aggregate_metrics.py paper/tools/test_aggregate_metrics.py
git commit -m "feat(p4): group the aggregator by the campaign axes and add a t interval"
```

---

## Task 9: Campaign statistics — S1–S6, contrasts, multiplicity, exclusions

This is the one genuinely new stage: nothing existing performs hypothesis
testing, so it is a new tool rather than a second aggregator.

**Files:**
- Create: `paper/tools/p4_statistics.py`
- Create: `paper/tools/test_p4_statistics.py`
- Modify: `CMakeLists.txt` (register `p4_statistics_tool`)

**Interfaces:**
- Consumes: block `index.csv` files from Task 6 and the raw `metrics.csv` they
  name; never opens a raw file for writing.
- Produces, all under `docs/evidence/p4-aggregate/`:
  - `run-outcomes.csv` — one row per run: every axis, plus `s1_completed`,
    `s1_completion_time`, `s2a_crashes`, `s2b_contacts`, `s3_formation_error`,
    `s4_deadlock`, `s5_mean_path_length`, `s6_separation_floor`,
    `s6_exact_fraction`, `status`.
  - `cell-summary.csv` — one row per cell per outcome: `n_attempted`,
    `n_included`, `mean`, `stddev`, `ci95_t_low`, `ci95_t_high`, or
    `wilson_low`/`wilson_high` for binary outcomes.
  - `contrasts.csv` — one row per ablation-versus-`apf-full` comparison:
    `paired_difference`, `welch_difference`, `welch_ci_low`, `welch_ci_high`,
    `welch_p`, `mannwhitney_p`, `newcombe_low`, `newcombe_high`, `family`
    (`confirmatory`/`exploratory`), `holm_rank`, `holm_threshold`,
    `holm_significant`.
  - `excluded-runs.csv` — every `timeout`, `process_failed` and `skipped` run
    with its reason.
- Public functions the tests pin: `wilson_interval(k, n)`,
  `welch(a, b)`, `newcombe(k1, n1, k2, n2)`, `mann_whitney_u(a, b)`,
  `holm_bonferroni(p_values, alpha)`, `run_outcomes(index_path)`.

- [ ] **Step 1: Write the failing tests with hand-calculated fixtures**

Every statistic is pinned by a value computed by hand, not by whatever the
implementation happens to produce:

```python
class Statistics(unittest.TestCase):
    def test_wilson_interval_matches_a_hand_calculation(self):
        # k=0, n=30, z=1.959963985: centre = z^2/2 / (n + z^2) = 0.059979...,
        # upper = (z^2/2 + z*sqrt(n/4 + z^2/4)) / (n + z^2).
        low, high = p4_statistics.wilson_interval(0, 30)
        self.assertAlmostEqual(low, 0.0, places=12)
        self.assertAlmostEqual(high, 0.113259, places=5)
        # k=n is symmetric.
        low, high = p4_statistics.wilson_interval(30, 30)
        self.assertAlmostEqual(low, 0.886741, places=5)
        self.assertAlmostEqual(high, 1.0, places=12)
        # k=15, n=30 is centred on 0.5.
        low, high = p4_statistics.wilson_interval(15, 30)
        self.assertAlmostEqual(0.5 * (low + high), 0.5, places=12)

    def test_welch_matches_a_hand_calculation(self):
        a = [1.0, 2.0, 3.0, 4.0, 5.0]          # mean 3, var 2.5
        b = [3.0, 4.0, 5.0, 6.0, 7.0]          # mean 5, var 2.5
        result = p4_statistics.welch(a, b)
        self.assertAlmostEqual(result.difference, -2.0, places=12)
        # se = sqrt(2.5/5 + 2.5/5) = 1.0, t = -2.0, df = 8 exactly.
        self.assertAlmostEqual(result.standard_error, 1.0, places=12)
        self.assertAlmostEqual(result.degrees_of_freedom, 8.0, places=9)
        self.assertAlmostEqual(result.t_statistic, -2.0, places=12)

    def test_welch_on_identical_samples_has_zero_difference(self):
        a = [1.0, 2.0, 3.0]
        result = p4_statistics.welch(a, list(a))
        self.assertAlmostEqual(result.difference, 0.0, places=12)
        self.assertGreater(result.p_value, 0.99)

    def test_mann_whitney_u_matches_a_hand_calculation(self):
        # Fully separated samples give U = 0 and U' = n1*n2.
        self.assertEqual(
            p4_statistics.mann_whitney_u([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]).u,
            0.0)
        # Interleaved [1,3,5] vs [2,4,6]: U = 6 - 3 = ... computed by hand as 2.
        self.assertEqual(
            p4_statistics.mann_whitney_u([1.0, 3.0, 5.0], [2.0, 4.0, 6.0]).u,
            2.0)

    def test_holm_bonferroni_rejects_in_rank_order(self):
        # Sorted p: 0.001, 0.01, 0.02, 0.04 against alpha/(m-i+1)
        # = 0.0125, 0.016667, 0.025, 0.05. The third fails, so the fourth is
        # not tested even though 0.04 < 0.05.
        flags = p4_statistics.holm_bonferroni([0.04, 0.001, 0.02, 0.01], 0.05)
        self.assertEqual(flags, [False, True, False, True])

    def test_holm_bonferroni_is_empty_safe(self):
        self.assertEqual(p4_statistics.holm_bonferroni([], 0.05), [])
```

Add an end-to-end case that builds a two-run fake index and its raw CSVs, and
asserts that a `timeout` run reaches `excluded-runs.csv` while a
`mission_incomplete` run stays in `run-outcomes.csv` as an S1 failure — that is
the failure-taxonomy rule, and it is the one most likely to be silently broken.

- [ ] **Step 2: Run to verify it fails**

```bash
python paper/tools/test_p4_statistics.py
```

Expected: `ModuleNotFoundError: No module named 'p4_statistics'`.

- [ ] **Step 3: Write `paper/tools/p4_statistics.py`**

Standard library only. Reuse `aggregate_metrics.student_t_quantile_975` and its
`_incomplete_beta` by importing them rather than reimplementing:

```python
"""P4 campaign statistics.

Reads immutable raw metrics and writes derived summaries to a separate tree.
Never opens a raw file for writing.

Every method here is fixed by docs/p4-campaign-design.md section 6 and was
chosen before any measurement existed:

  * continuous outcomes: mean, sample standard deviation, Student-t 95% CI;
  * binary outcomes: Wilson score 95% CI, which is well behaved at p = 0 and
    p = 1, where the success rates are expected to sit;
  * ablation contrasts: paired by seed, with Welch as the primary unpaired
    check and Mann-Whitney reported alongside; disagreement is reported, never
    resolved by dropping one;
  * multiplicity: Holm-Bonferroni at family-wise alpha = 0.05 over the
    confirmatory family of 4 ablations x 3 primary outcomes x 3 scenario
    configurations = 36 comparisons. Everything else is exploratory and carries
    no significance claim.
"""
```

Implement the run-level reductions exactly as §4.2 defines them, including:

```python
# S6 aggregates only rows whose minimum_separation is exact. A cell in which
# fewer than half the samples are exact is reported as not assessable rather
# than given a value, because a floor computed from a truncated search is not
# comparable with one that is exact.
EXACT_FRACTION_FLOOR = 0.5
```

- [ ] **Step 4: Run to verify it passes**

```bash
python paper/tools/test_p4_statistics.py
```

Expected: OK.

- [ ] **Step 5: Register the tool test**

```cmake
        add_test(
            NAME p4_statistics_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p4_statistics.py"
        )
        set_tests_properties(
            p4_statistics_tool PROPERTIES LABELS "p4;experiment;tools"
        )
```

- [ ] **Step 6: Run both matrices and commit**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

```bash
git add paper/tools/p4_statistics.py paper/tools/test_p4_statistics.py CMakeLists.txt
git commit -m "feat(p4): add campaign statistics with precommitted methods"
```

---

## Task 10: Block E — the ablation parity gate

The first task that produces recorded evidence. It is cheap (about a minute)
and it is a gate: everything after it is invalid if it fails.

**Files:**
- Create: `docs/evidence/p4-raw/block-e/**` (raw, immutable)

- [ ] **Step 1: Confirm the tree is clean and both matrices are green**

```bash
git status --short
```

Expected: empty.

- [ ] **Step 2: Re-run the P3 gate, so the baseline is green immediately before evidence is recorded**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw
```

Expected: exit 0, both small cells reused, no re-measurement.

- [ ] **Step 3: Run Block E**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block E
```

Expected: `P4 BLOCK E: all ablation parity cells green`, four
`parity.csv` + `parity.csv.metadata.json` pairs recorded.

- [ ] **Step 4: If any cell fails, stop**

A failure falsifies `docs/p4-campaign-design.md` §2.1. Record the failing cell
and its measured values in `docs/evidence/p4-ablation-campaign.md`, report, and
do not proceed. Do not widen a bound and do not edit a kernel.

- [ ] **Step 5: Commit the raw evidence**

```bash
git add docs/evidence/p4-raw/block-e
git commit -m "evidence(p4): ablation CPU/CUDA parity, four cells green"
```

---

## Task 11: Block 0 — calibration, and the approval checkpoint

**STOP FOR APPROVAL AFTER THIS TASK.** Blocks A–D are the expensive ones and
must not begin without it.

**Files:**
- Create: `docs/evidence/p4-raw/block-0/**` (raw, immutable)
- Modify: `docs/evidence/p4-ablation-campaign.md` (calibration section)

- [ ] **Step 1: Run the calibration probe**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block 0
```

Twelve runs, budgeted at 0.11 h.

- [ ] **Step 2: Compare measured wall time against the model**

```bash
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-0/index.csv --output-dir docs/evidence/p4-aggregate/block-0
```

For each of the twelve cells, compute `wall_seconds` divided by
`Get-ModelledRunSeconds`. Record every ratio in the evidence record, whatever
it says.

- [ ] **Step 3: Apply the halt rule**

If any ratio exceeds **1.5**, the campaign stops and is re-planned. The budget
may be revised; **no success criterion, bound, seed set or statistical method
may be touched** — those are fixed by the approved design record.

- [ ] **Step 4: Commit and report**

```bash
git add docs/evidence/p4-raw/block-0 docs/evidence/p4-aggregate/block-0 docs/evidence/p4-ablation-campaign.md
git commit -m "evidence(p4): calibration probe and measured-versus-budget ratios"
```

Then **stop** and report the measured ratios, the revised total budget, and
whether the halt rule was triggered. Wait for approval before Task 12.

---

## Task 12: Blocks A–D — the campaign

**Do not start without the approval from Task 11.**

Each block follows the same shape: run, verify the manifest, commit. What gets
committed is governed by `docs/evidence/p4-raw/.gitignore` from Task 6 — the
index, the raw manifest with a SHA-256 per file, every run's sidecar and every
`stderr.log`, but not the ~490 MB of `metrics.csv`, which is deposited with the
release. `git add` on the block directory is therefore safe; confirm it before
committing:

```bash
git add --dry-run docs/evidence/p4-raw/block-a | grep -c "metrics.csv"
```

Expected: `0`. If it is not zero, stop and fix the ignore rather than
committing the raw set.

- [ ] **Step 1: Block A — CPU scalability (0.90 h)**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block A -ContinueExpensive
```

```bash
git add docs/evidence/p4-raw/block-a
git commit -m "evidence(p4): block A, CPU scalability, 60 runs"
```

- [ ] **Step 2: Block B — ablation, both primary scenarios (4.70 h)**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block B -ContinueExpensive
```

```bash
git add docs/evidence/p4-raw/block-b
git commit -m "evidence(p4): block B, ablation across two primary scenarios, 1800 runs"
```

- [ ] **Step 3: Block C — density contrast (2.35 h)**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block C -ContinueExpensive
```

```bash
git add docs/evidence/p4-raw/block-c
git commit -m "evidence(p4): block C, sparse-versus-dense density contrast, 900 runs"
```

- [ ] **Step 4: Block D — throughput (0.35 h)**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p4_campaign.ps1 -Preset windows-cuda -Block D -ContinueExpensive
```

```bash
git add docs/evidence/p4-raw/block-d
git commit -m "evidence(p4): block D, throughput and telemetry cost, 320 runs"
```

- [ ] **Step 5: After each block, confirm the raw manifest is complete**

```bash
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-<x>/index.csv --output-dir docs/evidence/p4-aggregate/block-<x>
```

Every `timeout`, `process_failed` and `skipped` run must appear in
`excluded-runs.csv`. A block with zero failures is reported as such; a block
with failures reports them. Never re-run a failed cell into the same path — the
raw tree is immutable and the runner will refuse.

---

## Task 13: Aggregation, figures and the evidence record

**Files:**
- Create: `paper/tools/p4_figures.py`
- Create: `docs/evidence/p4-ablation-campaign.md`
- Create: `docs/evidence/p4-aggregate/**`

- [ ] **Step 1: Aggregate every block**

```bash
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-a/index.csv --output-dir docs/evidence/p4-aggregate/block-a
```

Repeat for `block-b`, `block-c`, `block-d`, then run the confirmatory family
across the combined `run-outcomes.csv` files so Holm–Bonferroni is applied once
over all 36 comparisons rather than per block.

- [ ] **Step 2: Write `paper/tools/p4_figures.py`**

Box plots for every distribution, never bar charts of means alone. Scalability
curves with Student-t intervals. **Every figure reads only from
`docs/evidence/p4-aggregate/`, contains no `assets/` content, and writes its
source CSV paths into the figure caption file** — claim C17 blocks any figure
containing rendered assets, and rule 3 requires every figure to name its
sources.

- [ ] **Step 3: Write `docs/evidence/p4-ablation-campaign.md`**

It must contain, at minimum:

- the hardware manifest reference and the single-machine limitation;
- every source CSV path with its SHA-256 from the block `raw-manifest.csv`
  files;
- the statistical method, naming both CI definitions in use (`group_ci95`
  normal-approximation, retained for P2 compatibility, and `group_ci95_t`
  Student-t, used for every P4 table);
- the repeat count for every cell, attempted and included;
- every failed, timed-out and skipped cell with its reason;
- the measured-versus-budget ratios from Task 11;
- the outcome of predictions P-1, P-2 and P-3, whichever way they fell;
- the limitations list from `docs/p4-campaign-design.md` §10, unabridged.

- [ ] **Step 4: Update `docs/paper-claims.md`**

Record the P4 date entry. **C16 and C17 stay `Unavailable`.** If Block D
produced end-to-end CPU/CUDA timing, add it as new evidence with its own
methodology statement and state explicitly that it does not validate C11's
N=1,250 threshold.

- [ ] **Step 5: Final verification**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw
git status --short
```

Expected: `dev` and `windows-cuda` both green and at or above their baselines,
the P3 gate still reusing its pinned cells, and a working tree containing only
intentional P4 changes. **No tag is created.**

- [ ] **Step 6: Commit**

```bash
git add paper/tools/p4_figures.py docs/evidence/p4-aggregate docs/evidence/p4-ablation-campaign.md docs/paper-claims.md
git commit -m "evidence(p4): campaign aggregation, figures and the evidence record"
```
