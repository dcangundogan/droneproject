#include "cuda/simulation_backend_cuda.hpp"
#include "sim/physics.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

void compare_state(
    const drone::SwarmState& expected, const drone::SwarmState& actual) {
    REQUIRE(actual.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        INFO("drone " << i);
        const std::array expected_values{
            expected.x[i], expected.y[i], expected.z[i],
            expected.vx[i], expected.vy[i], expected.vz[i],
            expected.roll[i], expected.pitch[i], expected.yaw[i],
            expected.motor_0[i], expected.motor_1[i],
            expected.motor_2[i], expected.motor_3[i],
            expected.battery[i], expected.health[i]};
        const std::array actual_values{
            actual.x[i], actual.y[i], actual.z[i],
            actual.vx[i], actual.vy[i], actual.vz[i],
            actual.roll[i], actual.pitch[i], actual.yaw[i],
            actual.motor_0[i], actual.motor_1[i],
            actual.motor_2[i], actual.motor_3[i],
            actual.battery[i], actual.health[i]};
        for (std::size_t component = 0; component < expected_values.size();
             ++component) {
            INFO("component " << component);
            REQUIRE(std::abs(
                expected_values[component] - actual_values[component]) <=
                1.0e-6F);
        }
        REQUIRE(actual.armed[i] == expected.armed[i]);
        REQUIRE(actual.crashed[i] == expected.crashed[i]);
    }
}

void compare_fixture(
    drone::SimulationConfig config,
    const drone::SwarmState& initial,
    const drone::VelocityCommands& commands) {
    for (const std::size_t substeps : {1U, 5U}) {
        drone::PhysicsEngine cpu(config);
        cpu.state() = initial;
        cpu.velocity_commands() = commands;
        for (std::size_t step = 0; step < substeps; ++step) {
            cpu.step(config.physics_dt);
        }

        auto cuda = drone::make_cuda_simulation_backend(
            config, drone::NeighborSearch::all_pairs);
        cuda->reset(initial);
        cuda->set_velocity_commands_for_test(commands);
        cuda->run_physics_for_test(config.physics_dt, substeps);
        REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
        compare_state(cpu.state(), cuda->download_state_for_test());
    }
}

std::pair<drone::SwarmState, drone::VelocityCommands> base_fixture() {
    drone::SimulationConfig config;
    config.num_drones = 1;
    drone::PhysicsEngine physics(config);
    physics.reset(1);
    auto state = physics.state();
    auto commands = physics.velocity_commands();
    state.z[0] = 5.0F;
    state.battery[0] = 75.0F;
    return {state, commands};
}

}  // namespace

TEST_CASE("P3 physics ports isolated reduced-order branches",
          "[p3][cuda][physics]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::SimulationConfig config;
    config.num_drones = 1;

    SECTION("unarmed fall and ground clamp") {
        auto [state, commands] = base_fixture();
        state.z[0] = 0.001F;
        state.vz[0] = -2.0F;
        compare_fixture(config, state, commands);
    }
    SECTION("armed hover motor lag") {
        auto [state, commands] = base_fixture();
        state.armed[0] = 1U;
        compare_fixture(config, state, commands);
    }
    SECTION("horizontal thrust tilt") {
        auto [state, commands] = base_fixture();
        state.armed[0] = 1U;
        state.roll[0] = -0.2F;
        state.pitch[0] = 0.25F;
        state.motor_0[0] = 0.6F;
        state.motor_1[0] = 0.6F;
        state.motor_2[0] = 0.6F;
        state.motor_3[0] = 0.6F;
        compare_fixture(config, state, commands);
    }
    SECTION("quadratic drag") {
        auto [state, commands] = base_fixture();
        state.vx[0] = 3.0F;
        state.vy[0] = -2.5F;
        state.vz[0] = 1.5F;
        compare_fixture(config, state, commands);
    }
    SECTION("XY and Z clamps") {
        auto [state, commands] = base_fixture();
        state.vx[0] = 20.0F;
        state.vy[0] = -20.0F;
        state.vz[0] = 20.0F;
        compare_fixture(config, state, commands);
    }
    SECTION("battery decrement and attitude filtering") {
        auto [state, commands] = base_fixture();
        state.armed[0] = 1U;
        commands.x[0] = 4.0F;
        commands.y[0] = -3.0F;
        commands.z[0] = 1.0F;
        compare_fixture(config, state, commands);
    }
}

TEST_CASE("P3 public CUDA simulation advances one full control tick",
          "[p3][cuda][physics][cadence]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::Simulation cpu(2, drone::BackendKind::cpu_parallel);
    drone::Simulation cuda(2, drone::BackendKind::cuda);
    cpu.step();
    cuda.step();
    REQUIRE(cuda.time() == 0.02F);
    compare_state(cpu.state(), cuda.synchronized_state());
}
