#include "cuda/simulation_backend_cuda.hpp"
#include "sim/physics.hpp"

#include <array>
#include <cstddef>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("P3 transition advancement preserves phase thresholds",
          "[p3][cuda][transition]") {
    int count = 0;
    if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0) {
        SKIP("CUDA runtime/device unavailable");
    }
    drone::SimulationConfig config;
    config.num_drones = 3U;
    drone::PhysicsEngine physics(config);
    auto state = physics.state();
    state.z[0] = 10.0F;
    state.z[1] = 20.0F;
    state.z[2] = 30.0F;
    state.crashed[2] = 1U;  // Crashed members never hold a phase open.
    const std::array phase2_x{4.0F, 5.0F, 6.0F};
    const std::array phase2_y{7.0F, 8.0F, 9.0F};
    const std::array phase2_z{10.0F, 20.0F, 30.0F};
    const std::array final_x{4.0F, 5.0F, 6.0F};
    const std::array final_y{7.0F, 8.0F, 9.0F};
    const std::array final_z{3.0F, 4.0F, 5.0F};
    const std::array<unsigned char, 3> layers{0U, 1U, 2U};
    const std::array<float, 4> layer_z{10.0F, 20.0F, 30.0F, 40.0F};
    const std::array<std::size_t, 2> subset{0U, 1U};

    auto cuda = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::all_pairs);
    cuda->reset(state);
    drone::ControlUpdate update;
    update.state = &state;
    update.phase2_x = phase2_x;
    update.phase2_y = phase2_y;
    update.phase2_z = phase2_z;
    update.final_x = final_x;
    update.final_y = final_y;
    update.final_z = final_z;
    update.transition_layers = layers;
    update.transition_indices = subset;
    update.layer_z = layer_z;
    update.transition_phase = drone::TransitionPhase::elevate;
    update.generations.transition = 1U;
    cuda->apply_control_updates(update);
    cuda->advance_transition_for_test();
    REQUIRE(cuda->transition_phase_for_test() == drone::TransitionPhase::move);
    auto moved = cuda->download_state_for_test();
    REQUIRE(moved.target_x[0] == phase2_x[0]);
    REQUIRE(moved.target_y[1] == phase2_y[1]);
    REQUIRE(moved.target_z[1] == phase2_z[1]);

    moved.x[0] = phase2_x[0];
    moved.y[0] = phase2_y[0];
    moved.x[1] = phase2_x[1];
    moved.y[1] = phase2_y[1];
    cuda->reset(moved);
    update.state = &moved;
    update.transition_phase = drone::TransitionPhase::move;
    update.generations.transition = 2U;
    cuda->apply_control_updates(update);
    cuda->advance_transition_for_test();
    REQUIRE(cuda->transition_phase_for_test() == drone::TransitionPhase::descend);
    const auto descending = cuda->download_state_for_test();
    REQUIRE(descending.target_z[0] == final_z[0]);
    REQUIRE(descending.target_z[1] == final_z[1]);

    auto finished = descending;
    finished.z[0] = final_z[0];
    finished.z[1] = final_z[1];
    cuda->reset(finished);
    update.state = &finished;
    update.transition_phase = drone::TransitionPhase::descend;
    update.generations.transition = 3U;
    cuda->apply_control_updates(update);
    cuda->advance_transition_for_test();
    REQUIRE(cuda->transition_phase_for_test() == drone::TransitionPhase::none);
}
