#include "core/ablation.hpp"
#include "sim/controller.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

void complete_formation_transition(drone::Simulation& simulation) {
    // Observe generated formation targets without waiting for long flights.
    // Place the fixture at each stage's commanded targets, then let the real
    // transition state machine advance; no slot coordinates are supplied here.
    for (int stage = 0; stage < 4 &&
         simulation.transition_phase() != drone::TransitionPhase::none; ++stage) {
        auto& state = simulation.mutable_state();
        for (std::size_t i = 0; i < state.size(); ++i) {
            state.x[i] = state.target_x[i];
            state.y[i] = state.target_y[i];
            state.z[i] = state.target_z[i];
            state.vx[i] = state.vy[i] = state.vz[i] = 0.0F;
        }
        simulation.step();
    }
    REQUIRE(simulation.transition_phase() == drone::TransitionPhase::none);
}

drone::SwarmState single_drone_state(
    float x, float y, float z, float vx, float vy, float vz,
    float tx, float ty, float tz
) {
    drone::SwarmState state;
    state.resize(1);
    state.x[0] = x; state.y[0] = y; state.z[0] = z;
    state.vx[0] = vx; state.vy[0] = vy; state.vz[0] = vz;
    state.target_x[0] = tx; state.target_y[0] = ty; state.target_z[0] = tz;
    state.armed[0] = 1U;
    return state;
}

drone::Obstacle box_at(
    float x, float y, float z, float ex, float ey, float ez
) {
    return drone::Obstacle::box({x, y, z}, {ex, ey, ez});
}

drone::Obstacle sphere_at(float x, float y, float z, float radius) {
    return drone::Obstacle::sphere({x, y, z}, radius);
}

drone::VelocityCommands command_for(
    const drone::SimulationConfig& config, const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles
) {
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
    std::size_t i
) {
    const float dx = a.x[i] - b.x[i];
    const float dy = a.y[i] - b.y[i];
    const float dz = a.z[i] - b.z[i];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void require_equal_command(
    const drone::VelocityCommands& actual,
    const drone::VelocityCommands& expected,
    std::size_t i
) {
    REQUIRE(actual.x[i] == expected.x[i]);
    REQUIRE(actual.y[i] == expected.y[i]);
    REQUIRE(actual.z[i] == expected.z[i]);
}

void require_naive_fixture_differences(
    const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles,
    bool compare_single_ablations
) {
    const auto command_with = [&](drone::ControllerAblation ablation) {
        drone::SimulationConfig config;
        drone::apply_controller_ablation(config, ablation);
        return command_for(config, state, obstacles);
    };

    const auto full = command_with(drone::ControllerAblation::apf_full);
    const auto naive = command_with(drone::ControllerAblation::apf_naive);
    drone::SimulationConfig reference;
    reference.obstacle_tangent_gain = 0.0F;
    reference.obstacle_lookahead_time = 0.0F;
    reference.drone_approach_boost = 0.0F;
    reference.obstacle_approach_boost = 0.0F;
    require_equal_command(naive, command_for(reference, state, obstacles), 0U);
    REQUIRE(command_distance(full, naive, 0U) > 0.10F);
    if (compare_single_ablations) {
        for (const auto single : {drone::ControllerAblation::apf_no_tangent,
                                  drone::ControllerAblation::apf_no_lookahead,
                                  drone::ControllerAblation::apf_no_closing_rate}) {
            INFO(drone::controller_ablation_name(single));
            REQUIRE(command_distance(command_with(single), naive, 0U) > 0.0F);
        }
    }
}

}  // namespace

TEST_CASE("P4 formation spacing override pins swarm extent across N",
          "[p4][density]") {
    SECTION("grid extent follows the pinned spacing across N") {
        const auto extent_of = [](std::size_t count, float spacing) {
            drone::Simulation simulation(count);
            simulation.set_formation_spacing_override(spacing);
            simulation.reset();
            simulation.takeoff(8.0F);
            simulation.formation_grid();
            complete_formation_transition(simulation);
            const auto& state = simulation.state();
            float minimum = state.target_x[0];
            float maximum = state.target_x[0];
            for (std::size_t i = 0; i < count; ++i) {
                minimum = std::min(minimum, state.target_x[i]);
                maximum = std::max(maximum, state.target_x[i]);
            }
            return maximum - minimum;
        };

        // ceil(sqrt(N)) columns: (10 - 1) * 6 and (32 - 1) * 6 metres.
        const float pinned_100 = extent_of(100, 6.0F);
        const float pinned_1000 = extent_of(1000, 6.0F);
        REQUIRE(pinned_100 == Catch::Approx(54.0F).margin(0.5F));
        REQUIRE(pinned_1000 == Catch::Approx(186.0F).margin(1.0F));
        const float automatic_100 = extent_of(100, 0.0F);
        const float automatic_1000 = extent_of(1000, 0.0F);
        REQUIRE(automatic_100 > pinned_100 * 2.0F);
        REQUIRE(automatic_1000 > pinned_1000 * 10.0F);
    }

    SECTION("override and explicit spacing agree on both formation paths") {
        struct Formation {
            drone::FormationKind kind;
            void (drone::Simulation::*apply)(float);
        };
        const Formation formations[] = {
            {drone::FormationKind::grid, &drone::Simulation::formation_grid},
            {drone::FormationKind::v, &drone::Simulation::formation_v},
            {drone::FormationKind::column, &drone::Simulation::formation_column},
            {drone::FormationKind::arrow, &drone::Simulation::formation_arrow},
            {drone::FormationKind::rings, &drone::Simulation::formation_rings},
        };
        for (const auto& formation : formations) {
            for (const bool subset : {false, true}) {
                INFO("formation=" << static_cast<int>(formation.kind)
                     << " subset=" << subset);
                const auto targets_for = [&](float spacing, float parameter) {
                    drone::Simulation simulation(9);
                    simulation.set_formation_spacing_override(spacing);
                    simulation.reset();
                    simulation.takeoff(8.0F);
                    if (subset) {
                        const std::array<std::size_t, 5> indices{0, 2, 4, 6, 8};
                        simulation.set_formation(indices, formation.kind, parameter);
                    } else {
                        (simulation.*formation.apply)(parameter);
                    }
                    complete_formation_transition(simulation);
                    std::vector<std::array<float, 3>> targets;
                    const auto& state = simulation.state();
                    for (std::size_t i = 0; i < state.size(); ++i) {
                        targets.push_back({state.target_x[i], state.target_y[i],
                                           state.target_z[i]});
                    }
                    return targets;
                };
                const auto explicit_six = targets_for(0.0F, 6.0F);
                REQUIRE(targets_for(6.0F, 0.0F) == explicit_six);
                REQUIRE(targets_for(12.0F, 6.0F) == explicit_six);
                REQUIRE(targets_for(0.0F, 0.0F) != explicit_six);
            }
        }
    }
}

TEST_CASE("P4 ablation names round-trip", "[p4][ablation]") {
    for (const auto* name : {"apf-full", "apf-no-tangent", "apf-no-lookahead",
                             "apf-no-closing-rate", "apf-naive"}) {
        drone::ControllerAblation ablation{};
        REQUIRE(drone::parse_controller_ablation(name, ablation));
        REQUIRE(drone::controller_ablation_name(ablation) == name);
    }
    drone::ControllerAblation unused{};
    REQUIRE_FALSE(drone::parse_controller_ablation("unknown", unused));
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

TEST_CASE("P4 apf-no-tangent removes exactly the tangential obstacle term",
          "[p4][ablation]") {
    const std::vector<drone::Obstacle> obstacles{
        box_at(0.0F, 0.0F, 8.0F, 2.0F, 2.0F, 2.0F)};
    const auto state = single_drone_state(
        -5.0F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F,
        30.0F, 0.0F, 8.0F);

    drone::SimulationConfig defaults;
    auto ablated = defaults;
    drone::apply_controller_ablation(
        ablated, drone::ControllerAblation::apf_no_tangent);
    auto reference = defaults;
    reference.obstacle_tangent_gain = 0.0F;

    const auto full = command_for(defaults, state, obstacles);
    const auto ablation = command_for(ablated, state, obstacles);
    require_equal_command(ablation, command_for(reference, state, obstacles), 0U);
    REQUIRE(command_distance(full, ablation, 0U) > 0.10F);
}

TEST_CASE("P4 apf-no-lookahead removes exactly the predictive SDF sample",
          "[p4][ablation]") {
    const std::vector<drone::Obstacle> obstacles{
        sphere_at(0.0F, 0.0F, 8.0F, 8.0F)};
    const auto state = single_drone_state(
        -13.5F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F,
        30.0F, 0.0F, 8.0F);

    drone::SimulationConfig defaults;
    auto ablated = defaults;
    drone::apply_controller_ablation(
        ablated, drone::ControllerAblation::apf_no_lookahead);
    auto reference = defaults;
    reference.obstacle_lookahead_time = 0.0F;

    const auto full = command_for(defaults, state, obstacles);
    const auto ablation = command_for(ablated, state, obstacles);
    const auto no_obstacle = command_for(ablated, state, {});
    require_equal_command(ablation, command_for(reference, state, obstacles), 0U);
    require_equal_command(ablation, no_obstacle, 0U);
    REQUIRE(command_distance(full, ablation, 0U) > 0.10F);
}

TEST_CASE("P4 apf-no-closing-rate removes both closing-rate boosts",
          "[p4][ablation]") {
    SECTION("inter-drone boost") {
        drone::SwarmState state;
        state.resize(2);
        state.x[0] = -1.0F; state.x[1] = 1.0F;
        state.z[0] = 8.0F; state.z[1] = 8.0F;
        state.vx[0] = 4.0F; state.vx[1] = -4.0F;
        state.target_x[0] = 1.0F; state.target_x[1] = -1.0F;
        state.target_z[0] = 8.0F; state.target_z[1] = 8.0F;
        state.armed[0] = 1U; state.armed[1] = 1U;

        drone::SimulationConfig defaults;
        auto ablated = defaults;
        drone::apply_controller_ablation(
            ablated, drone::ControllerAblation::apf_no_closing_rate);
        auto reference = defaults;
        reference.drone_approach_boost = 0.0F;
        reference.obstacle_approach_boost = 0.0F;

        const auto full = command_for(defaults, state, {});
        const auto ablation = command_for(ablated, state, {});
        require_equal_command(ablation, command_for(reference, state, {}), 0U);
        REQUIRE(command_distance(full, ablation, 0U) > 0.10F);
    }

    SECTION("obstacle boost") {
        const std::vector<drone::Obstacle> obstacles{
            sphere_at(0.0F, 0.0F, 8.0F, 8.0F)};
        const auto state = single_drone_state(
            -10.0F, 0.0F, 8.0F, 0.5F, 5.0F, 0.0F,
            -9.9F, 0.0F, 8.0F);

        drone::SimulationConfig defaults;
        auto ablated = defaults;
        drone::apply_controller_ablation(
            ablated, drone::ControllerAblation::apf_no_closing_rate);
        auto reference = defaults;
        reference.drone_approach_boost = 0.0F;
        reference.obstacle_approach_boost = 0.0F;

        const auto full = command_for(defaults, state, obstacles);
        const auto ablation = command_for(ablated, state, obstacles);
        require_equal_command(
            ablation, command_for(reference, state, obstacles), 0U);
        REQUIRE(command_distance(full, ablation, 0U) > 0.10F);
    }
}

TEST_CASE("P4 apf-naive is inert and live on both fixture classes",
          "[p4][ablation]") {
    SECTION("obstacle fixture") {
        const std::vector<drone::Obstacle> obstacles{
            box_at(0.0F, 0.0F, 8.0F, 2.0F, 2.0F, 2.0F)};
        const auto state = single_drone_state(
            -5.0F, 0.0F, 8.0F, 5.0F, 0.0F, 0.0F,
            30.0F, 0.0F, 8.0F);
        require_naive_fixture_differences(state, obstacles, true);
    }

    SECTION("inter-drone fixture") {
        drone::SwarmState state;
        state.resize(2);
        state.x[0] = -1.0F; state.x[1] = 1.0F;
        state.z[0] = 8.0F; state.z[1] = 8.0F;
        state.vx[0] = 4.0F; state.vx[1] = -4.0F;
        state.target_x[0] = 1.0F; state.target_x[1] = -1.0F;
        state.target_z[0] = 8.0F; state.target_z[1] = 8.0F;
        state.armed[0] = 1U; state.armed[1] = 1U;
        require_naive_fixture_differences(state, {}, false);
    }
}
