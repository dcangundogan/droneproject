#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <vector>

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
