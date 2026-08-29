#include "core/config.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("fresh collision stops both drones instantly", "[crash][phase3]") {
    drone::Simulation simulation(2);
    auto& state = simulation.mutable_state();
    state.x[0] = 0.0F;
    state.x[1] = 0.1F;
    state.z[0] = state.z[1] = 5.0F;
    state.vx[0] = 5.0F;
    state.vx[1] = -5.0F;
    state.motor_0[0] = state.motor_1[0] = 0.7F;
    state.motor_0[1] = state.motor_1[1] = 0.7F;
    state.armed[0] = state.armed[1] = 1U;

    simulation.detect_crashes();

    REQUIRE(state.crashed[0] == 1U);
    REQUIRE(state.crashed[1] == 1U);
    REQUIRE(state.vx[0] == 0.0F);
    REQUIRE(state.vx[1] == 0.0F);
    REQUIRE(state.motor_0[0] == 0.0F);
    REQUIRE(state.motor_0[1] == 0.0F);
}

TEST_CASE("live drone does not cascade through an existing wreck", "[crash][phase3]") {
    drone::Simulation simulation(3);
    auto& state = simulation.mutable_state();
    state.crashed[0] = 1U;
    state.x[0] = 0.0F;
    state.x[1] = 0.1F;
    state.x[2] = 50.0F;
    state.z[0] = state.z[1] = state.z[2] = 5.0F;
    state.armed[1] = state.armed[2] = 1U;

    simulation.detect_crashes();

    REQUIRE(state.crashed[0] == 1U);
    REQUIRE(state.crashed[1] == 0U);
    REQUIRE(state.crashed[2] == 0U);
}

TEST_CASE("obstacle penetration crashes and disarms", "[crash][phase3]") {
    drone::Simulation simulation(1);
    simulation.set_obstacles({
        drone::Obstacle::sphere({0.0F, 0.0F, 5.0F}, 2.0F),
    });
    auto& state = simulation.mutable_state();
    state.x[0] = 0.0F;
    state.y[0] = 0.0F;
    state.z[0] = 5.0F;
    state.vx[0] = 4.0F;
    state.motor_0[0] = 0.7F;
    state.armed[0] = 1U;

    simulation.detect_crashes();
    REQUIRE(state.crashed[0] == 1U);
    REQUIRE(state.armed[0] == 0U);
    REQUIRE(state.vx[0] == 0.0F);
    REQUIRE(state.motor_0[0] == 0.0F);

    simulation.takeoff(8.0F);
    REQUIRE(state.armed[0] == 0U);
}

TEST_CASE("waypoint cancels an active formation transition", "[transition][phase3]") {
    drone::Simulation simulation(4);
    simulation.takeoff(8.0F);
    simulation.formation_grid();
    REQUIRE(simulation.transition_phase() != drone::Simulation::TransitionPhase::none);
    simulation.set_waypoint(35.0F, 35.0F, 8.0F);
    REQUIRE(simulation.transition_phase() == drone::Simulation::TransitionPhase::none);
}

// docs/collision-model.md: three separate distances are in play. These cases
// pin the two that concern crash detection so a future edit cannot silently
// merge them.
TEST_CASE("legacy crash trigger is 0.3 m centre-to-centre", "[crash][collision-model][p0]") {
    const drone::SimulationConfig config;
    REQUIRE(config.collision_radius == 0.3F);

    // The threshold is the whole pair distance, not a per-vehicle radius, and
    // the comparison in src/sim/crash.cpp is strict.
    const auto pair_crashes = [](float separation) {
        drone::Simulation simulation(2);
        auto& state = simulation.mutable_state();
        state.x[0] = 0.0F;
        state.x[1] = separation;
        state.z[0] = state.z[1] = 5.0F;
        state.armed[0] = state.armed[1] = 1U;
        simulation.detect_crashes();
        return state.crashed[0] == 1U && state.crashed[1] == 1U;
    };

    REQUIRE(pair_crashes(0.29F));
    REQUIRE_FALSE(pair_crashes(0.3F));
    REQUIRE_FALSE(pair_crashes(0.31F));
}

TEST_CASE(
    "the conservative contact threshold is configuration-derived and unused by crash detection",
    "[crash][collision-model][p0]"
) {
    const drone::SimulationConfig config;

    // Circumscribed vehicle radius approximation, then the pair threshold.
    const float vehicle_radius = config.arm_length + config.prop_diameter * 0.5F;
    const float contact_threshold = 2.0F * vehicle_radius;
    REQUIRE(vehicle_radius == Catch::Approx(0.327F).margin(1e-6));
    REQUIRE(contact_threshold == Catch::Approx(0.654F).margin(1e-6));

    // The legacy trigger is the less-sensitive of the two: a pair separated by
    // less than the geometry-derived threshold but more than 0.3 m is NOT
    // crashed, which is exactly how the legacy trigger undercounts.
    REQUIRE(config.collision_radius < contact_threshold);

    drone::Simulation simulation(2);
    auto& state = simulation.mutable_state();
    state.x[0] = 0.0F;
    state.x[1] = 0.5F;  // inside 0.654 m, outside 0.3 m
    state.z[0] = state.z[1] = 5.0F;
    state.armed[0] = state.armed[1] = 1U;
    simulation.detect_crashes();

    REQUIRE(state.crashed[0] == 0U);
    REQUIRE(state.crashed[1] == 0U);
}
