#include "cuda/simulation_backend_cuda.hpp"
#include "sim/physics.hpp"

#include <array>
#include <cstddef>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

drone::SwarmState crash_state(std::size_t count) {
    drone::SimulationConfig config;
    config.num_drones = count;
    drone::PhysicsEngine physics(config);
    auto state = physics.state();
    for (std::size_t i = 0; i < count; ++i) {
        state.x[i] = static_cast<float>(i) * 10.0F;
        state.z[i] = 5.0F;
        state.vx[i] = 2.0F;
        state.vy[i] = -1.0F;
        state.vz[i] = 0.5F;
        state.armed[i] = 1U;
        state.motor_0[i] = state.motor_1[i] = 0.6F;
        state.motor_2[i] = state.motor_3[i] = 0.6F;
    }
    return state;
}

drone::SwarmState run_crash(
    drone::SwarmState state,
    std::span<const drone::Obstacle> obstacles = {}) {
    drone::SimulationConfig config;
    config.num_drones = state.size();
    auto cuda = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::spatial_grid);
    cuda->reset(state);
    if (!obstacles.empty()) {
        drone::ControlUpdate update;
        update.state = &state;
        update.obstacles = obstacles;
        update.generations.obstacle = 1U;
        cuda->apply_control_updates(update);
    }
    cuda->detect_crashes_for_test();
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
    return cuda->download_state_for_test();
}

void require_stopped(const drone::SwarmState& state, std::size_t index) {
    REQUIRE(state.crashed[index] == 1U);
    REQUIRE(state.armed[index] == 0U);
    REQUIRE(state.vx[index] == 0.0F);
    REQUIRE(state.vy[index] == 0.0F);
    REQUIRE(state.vz[index] == 0.0F);
    REQUIRE(state.motor_0[index] == 0.0F);
    REQUIRE(state.motor_1[index] == 0.0F);
    REQUIRE(state.motor_2[index] == 0.0F);
    REQUIRE(state.motor_3[index] == 0.0F);
}

}  // namespace

TEST_CASE("P3 crash margins preserve exact device bytes", "[p3][cuda][crash]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    auto below = crash_state(2U);
    below.x[1] = 0.20F;
    const auto collided = run_crash(below);
    require_stopped(collided, 0U);
    require_stopped(collided, 1U);

    auto above = crash_state(2U);
    above.x[1] = 0.40F;
    const auto separated = run_crash(above);
    REQUIRE(separated.crashed[0] == 0U);
    REQUIRE(separated.crashed[1] == 0U);

    auto penetrating = crash_state(1U);
    const std::array obstacle{
        drone::Obstacle::sphere({0.0F, 0.0F, 5.0F}, 1.0F)};
    require_stopped(run_crash(penetrating, obstacle), 0U);
    penetrating.x[0] = 1.5F;
    REQUIRE(run_crash(penetrating, obstacle).crashed[0] == 0U);
}

TEST_CASE("P3 crash candidate mask ignores wreck-live contact",
          "[p3][cuda][crash][mask]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    auto wreck_live = crash_state(3U);
    wreck_live.crashed[0] = 1U;
    wreck_live.armed[0] = 0U;
    wreck_live.x[0] = 0.0F;
    wreck_live.x[1] = 0.10F;
    wreck_live.x[2] = 5.0F;
    const auto masked = run_crash(wreck_live);
    REQUIRE(masked.crashed[0] == 1U);
    REQUIRE(masked.crashed[1] == 0U);
    REQUIRE(masked.crashed[2] == 0U);

    auto all_live = crash_state(3U);
    all_live.x[0] = 5.0F;
    all_live.x[1] = 0.10F;
    all_live.x[2] = 0.20F;
    const auto symmetric = run_crash(all_live);
    REQUIRE(symmetric.crashed[0] == 0U);
    require_stopped(symmetric, 1U);
    require_stopped(symmetric, 2U);
}
