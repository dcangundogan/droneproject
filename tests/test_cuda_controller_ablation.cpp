#include "core/ablation.hpp"
#include "cuda/simulation_backend_cuda.hpp"
#include "sim/controller.hpp"
#include "sim/obstacles.hpp"

#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

// Task 1 injects the ablation where Simulation builds its configuration and
// hands the same object to ControllerCpu and to the CUDA facade, so no kernel
// change is needed (docs/p4-campaign-design.md section 2.1). That is a design
// claim, and this file confirms or falsifies it: an ablation that silently
// applied on CPU only would make every CUDA ablation cell in campaign blocks B
// and C wrong, undetectably.
//
// The comparison is made on velocity commands rather than on a flown
// trajectory. A scripted mission converges every drone onto one waypoint, so a
// path difference washes out by the final tick, and a swarm squeezed past an
// obstacle drives the closest pair towards the 2 m separation-warning
// threshold, which makes the P3 guard bands classify the checkpoint
// inadmissible rather than passing. Comparing commands measures the ablated
// term itself, on exactly the fixtures tests/test_controller_ablation.cpp
// already proves are live, against the same 0.10 m/s margin fixed by
// docs/p4-campaign-design.md section 2.2. No threshold here is new.

// Obstacles reach the device through apply_control_updates, which uploads them
// when the obstacle generation changes; compute_control_for_test then runs
// against the resident buffer.
void upload_obstacles(
    drone::CudaSimulationBackend& backend, const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles) {
    drone::ControlUpdate update;
    update.state = &state;
    update.obstacles = obstacles;
    update.transition_phase = drone::TransitionPhase::none;
    update.generations.obstacle = 1U;
    backend.apply_control_updates(update);
}

drone::VelocityCommands cpu_command(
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

std::vector<float> cuda_command(
    const drone::SimulationConfig& config, const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles) {
    drone::SimulationConfig sized = config;
    sized.num_drones = state.size();
    auto backend = drone::make_cuda_simulation_backend(
        sized, drone::NeighborSearch::all_pairs);
    backend->reset(state);
    if (!obstacles.empty()) {
        upload_obstacles(*backend, state, obstacles);
    }
    backend->compute_control_for_test();
    return backend->download_velocity_commands_for_test();
}

// Runs one ablation on both paths, requires the device to agree with the CPU
// reference, and returns the agreed command for the liveness comparison.
drone::VelocityCommands agree_on(
    drone::ControllerAblation ablation, const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles) {
    drone::SimulationConfig config;
    drone::apply_controller_ablation(config, ablation);

    const auto expected = cpu_command(config, state, obstacles);
    const auto actual = cuda_command(config, state, obstacles);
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

float command_distance(
    const drone::VelocityCommands& a, const drone::VelocityCommands& b,
    std::size_t i) {
    const float dx = a.x[i] - b.x[i];
    const float dy = a.y[i] - b.y[i];
    const float dz = a.z[i] - b.z[i];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// The obstacle fixture from tests/test_controller_ablation.cpp: one drone at
// 3 m signed distance from a box, flying at it with its target directly
// beyond. Live for the tangent and lookahead terms.
drone::SwarmState obstacle_fixture_state() {
    drone::SwarmState state;
    state.resize(1);
    state.x[0] = -5.0F; state.y[0] = 0.0F; state.z[0] = 8.0F;
    state.vx[0] = 5.0F; state.vy[0] = 0.0F; state.vz[0] = 0.0F;
    state.target_x[0] = 30.0F; state.target_y[0] = 0.0F; state.target_z[0] = 8.0F;
    state.armed[0] = 1U;
    return state;
}

std::vector<drone::Obstacle> obstacle_fixture_obstacles() {
    return {drone::Obstacle::box({0.0F, 0.0F, 8.0F}, {2.0F, 2.0F, 2.0F})};
}

// The obstacle closing-rate fixture: 2 m signed distance from a sphere with a
// mostly tangential velocity carrying a 0.5 m/s inward component, and a target
// inside position_deadband so the attraction contributes no commanded speed
// and the xy speed clamp cannot erase the boost.
drone::SwarmState obstacle_boost_fixture_state() {
    drone::SwarmState state;
    state.resize(1);
    state.x[0] = -10.0F; state.y[0] = 0.0F; state.z[0] = 8.0F;
    state.vx[0] = 0.5F; state.vy[0] = 5.0F; state.vz[0] = 0.0F;
    state.target_x[0] = -9.9F; state.target_y[0] = 0.0F; state.target_z[0] = 8.0F;
    state.armed[0] = 1U;
    return state;
}

std::vector<drone::Obstacle> obstacle_boost_fixture_obstacles() {
    return {drone::Obstacle::sphere({0.0F, 0.0F, 8.0F}, 8.0F)};
}

// The inter-drone fixture: two drones 2 m apart closing at 4 m/s each, with no
// obstacle, so the drone half of the closing-rate boost is what moves.
drone::SwarmState inter_drone_fixture_state() {
    drone::SwarmState state;
    state.resize(2);
    state.x[0] = -1.0F; state.x[1] = 1.0F;
    state.z[0] = 8.0F; state.z[1] = 8.0F;
    state.vx[0] = 4.0F; state.vx[1] = -4.0F;
    state.target_x[0] = 1.0F; state.target_x[1] = -1.0F;
    state.target_z[0] = 8.0F; state.target_z[1] = 8.0F;
    state.armed[0] = 1U; state.armed[1] = 1U;
    return state;
}

// Requires device agreement for apf-full and for each listed ablation, and
// requires each ablation to move the command by more than the fixed margin.
// Agreement is evidence only if the ablation changed something: without the
// liveness half the test would pass for an ablation that reached neither
// backend.
void check_fixture(
    const drone::SwarmState& state,
    std::span<const drone::Obstacle> obstacles,
    std::span<const drone::ControllerAblation> ablations) {
    const auto full = agree_on(
        drone::ControllerAblation::apf_full, state, obstacles);
    for (const auto ablation : ablations) {
        INFO(drone::controller_ablation_name(ablation));
        const auto ablated = agree_on(ablation, state, obstacles);
        REQUIRE(command_distance(full, ablated, 0U) > 0.10F);
    }
}

}  // namespace

TEST_CASE("P4 the obstacle ablations apply identically on CPU and CUDA",
          "[p4][cuda][ablation]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");

    const drone::ControllerAblation ablations[] = {
        drone::ControllerAblation::apf_no_tangent,
        drone::ControllerAblation::apf_no_lookahead,
        drone::ControllerAblation::apf_naive,
    };
    check_fixture(
        obstacle_fixture_state(), obstacle_fixture_obstacles(), ablations);
}

TEST_CASE("P4 the obstacle closing-rate ablation applies identically "
          "on CPU and CUDA", "[p4][cuda][ablation]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");

    const drone::ControllerAblation ablations[] = {
        drone::ControllerAblation::apf_no_closing_rate,
        drone::ControllerAblation::apf_naive,
    };
    check_fixture(
        obstacle_boost_fixture_state(), obstacle_boost_fixture_obstacles(),
        ablations);
}

TEST_CASE("P4 the inter-drone closing-rate ablation applies identically "
          "on CPU and CUDA", "[p4][cuda][ablation]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");

    const drone::ControllerAblation ablations[] = {
        drone::ControllerAblation::apf_no_closing_rate,
        drone::ControllerAblation::apf_naive,
    };
    check_fixture(
        inter_drone_fixture_state(), {}, ablations);
}
