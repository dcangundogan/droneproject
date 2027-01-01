#include "core/config.hpp"
#include "sim/physics.hpp"
#include "sim/simulation.hpp"
#include "support/golden_trace.hpp"

#include <cmath>
#include <filesystem>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace {

void check_fixture(std::size_t count) {
    const auto path = std::filesystem::path(DRONE_TEST_DATA_DIR) /
        ("physics_substep_n" + std::to_string(count) + "_seed42.json");
    const auto trace = drone::test::GoldenTrace::load(path);
    REQUIRE(trace.tick_count() == 2);
    REQUIRE(trace.drone_count() == count);
    REQUIRE(trace.stride() == 19);

    drone::SimulationConfig config;
    config.num_drones = count;
    config.legacy_linear_motor_command = true;
    drone::PhysicsEngine physics(config);
    auto& state = physics.state();
    auto& commands = physics.velocity_commands();

    for (std::size_t i = 0; i < count; ++i) {
        const auto sample = trace.drone(0, i);
        state.x[i] = sample[0];
        state.y[i] = sample[1];
        state.z[i] = sample[2];
        state.vx[i] = sample[3];
        state.vy[i] = sample[4];
        state.vz[i] = sample[5];
        state.roll[i] = sample[6];
        state.pitch[i] = sample[7];
        state.yaw[i] = sample[8];
        state.motor_0[i] = sample[9];
        state.motor_1[i] = sample[10];
        state.motor_2[i] = sample[11];
        state.motor_3[i] = sample[12];
        commands.x[i] = sample[13];
        commands.y[i] = sample[14];
        commands.z[i] = sample[15];
        state.battery[i] = sample[16];
        state.health[i] = sample[17];
        state.armed[i] = static_cast<unsigned char>(sample[18]);
    }

    physics.step(config.physics_dt);

    for (std::size_t i = 0; i < count; ++i) {
        const auto expected = trace.drone(1, i);
        const float actual[] = {
            state.x[i], state.y[i], state.z[i],
            state.vx[i], state.vy[i], state.vz[i],
            state.roll[i], state.pitch[i], state.yaw[i],
            state.motor_0[i], state.motor_1[i], state.motor_2[i], state.motor_3[i],
            commands.x[i], commands.y[i], commands.z[i],
            state.battery[i], state.health[i], static_cast<float>(state.armed[i]),
        };
        for (std::size_t component = 0; component < trace.stride(); ++component) {
            REQUIRE(std::abs(actual[component] - expected[component]) <= 1.0e-6F);
        }
    }
}

}  // namespace

TEST_CASE("one physics substep matches the Python float32 oracle", "[physics][parity][phase1]") {
    SECTION("N=25") { check_fixture(25); }
    SECTION("N=1000") { check_fixture(1000); }
}

TEST_CASE("a zero velocity command holds an armed vehicle level", "[physics][hover]") {
    const auto settled_vertical_speed = [](bool legacy) {
        drone::SimulationConfig config;
        config.num_drones = 1;
        config.legacy_linear_motor_command = legacy;
        drone::PhysicsEngine physics(config);
        physics.reset(1);
        physics.state().z[0] = 1000.0F;
        physics.state().armed[0] = 1U;
        for (int step = 0; step < 2500; ++step) physics.step(config.physics_dt);
        return physics.state().vz[0];
    };
    REQUIRE(std::abs(settled_vertical_speed(false)) <= 0.01F);
    // The retired oracle's mapping sinks under the same command.
    REQUIRE(settled_vertical_speed(true) < -1.0F);
}

TEST_CASE("takeoff settles at the commanded altitude", "[physics][hover]") {
    drone::Simulation simulation(1);
    simulation.set_obstacles({});
    simulation.takeoff(8.0F);
    for (int tick = 0; tick < 600; ++tick) simulation.step();
    // The controller's position deadband is 0.15 m.
    REQUIRE(std::abs(simulation.state().z[0] - 8.0F) <= 0.16F);
}
