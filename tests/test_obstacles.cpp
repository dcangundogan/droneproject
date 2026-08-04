#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/controller.hpp"
#include "sim/obstacles.hpp"
#include "sim/physics.hpp"

#include <cmath>
#include <vector>

#include <catch2/catch_test_macros.hpp>

TEST_CASE("shape SDFs are signed and point outward", "[obstacles][phase3]") {
    const auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 2.0F);
    const auto cylinder = drone::Obstacle::cylinder(
        {0.0F, 0.0F, 5.0F}, 3.0F, 10.0F
    );
    const auto box = drone::Obstacle::box(
        {0.0F, 0.0F, 5.0F}, {3.0F, 4.0F, 5.0F}
    );

    const auto sphere_sample = drone::sample_sdf(sphere, {3.0F, 0.0F, 0.0F});
    REQUIRE(std::abs(sphere_sample.distance - 1.0F) <= 1.0e-6F);
    REQUIRE(sphere_sample.normal.x == 1.0F);
    REQUIRE(drone::sample_sdf(sphere, {1.0F, 0.0F, 0.0F}).distance < 0.0F);

    REQUIRE(drone::sample_sdf(cylinder, {0.0F, 0.0F, 5.0F}).distance < 0.0F);
    REQUIRE(std::abs(
        drone::sample_sdf(cylinder, {4.0F, 0.0F, 5.0F}).distance - 1.0F
    ) <= 1.0e-6F);
    REQUIRE(drone::sample_sdf(box, {0.0F, 0.0F, 5.0F}).distance < 0.0F);
    REQUIRE(std::abs(
        drone::sample_sdf(box, {4.0F, 0.0F, 5.0F}).distance - 1.0F
    ) <= 1.0e-6F);
}

TEST_CASE("obstacle-top guard blocks a vertical descent", "[obstacles][phase3]") {
    drone::SimulationConfig config;
    config.num_drones = 1;
    drone::SwarmState state;
    state.resize(1);
    state.x[0] = 0.0F;
    state.y[0] = 0.0F;
    state.z[0] = 12.0F;
    state.target_x[0] = 0.0F;
    state.target_y[0] = 0.0F;
    state.target_z[0] = 0.0F;
    drone::VelocityCommands commands;
    commands.resize(1);
    drone::ControllerCpu controller(config);
    const std::vector obstacles{
        drone::Obstacle::cylinder({0.0F, 0.0F, 5.0F}, 4.0F, 10.0F),
    };
    controller.set_obstacles(obstacles);

    controller.compute(state, commands, 0.02F);
    REQUIRE(commands.z[0] >= 0.0F);

    state.x[0] = 30.0F;
    state.target_x[0] = 30.0F;
    controller.compute(state, commands, 0.02F);
    REQUIRE(commands.z[0] < 0.0F);
}
