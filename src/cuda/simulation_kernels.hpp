#pragma once

#include "core/config.hpp"

#include <cstddef>
#include <cstdint>

#include <cuda_runtime_api.h>

namespace drone::cuda {

struct SimulationBuffers {
    const float* positions = nullptr;
    const float* velocities = nullptr;
    const float* targets = nullptr;
    const float* speed_limits = nullptr;
    float* velocity_commands = nullptr;
};

struct ControllerLaunch {
    SimulationBuffers buffers;
    std::size_t count = 0U;
    SimulationConfig config;
    bool use_grid = false;
    float cell_size = 1.0F;
    std::size_t bucket_count = 0U;
    const std::uint32_t* grid_offsets = nullptr;
    const std::uint64_t* sorted_grid_keys = nullptr;
    struct DeviceObstacle* obstacles = nullptr;
    std::size_t obstacle_count = 0U;
};

struct DeviceObstacle {
    int type = 0;
    float center_x = 0.0F;
    float center_y = 0.0F;
    float center_z = 0.0F;
    float extent_x = 0.0F;
    float extent_y = 0.0F;
    float extent_z = 0.0F;
    float radius = 0.0F;
    float half_height = 0.0F;
};

struct PhysicsLaunch {
    float* positions = nullptr;
    float* velocities = nullptr;
    float* roll = nullptr;
    float* pitch = nullptr;
    float* motors = nullptr;
    float* battery = nullptr;
    const unsigned char* armed = nullptr;
    const float* velocity_commands = nullptr;
    std::size_t count = 0U;
    SimulationConfig config;
    float dt = 0.004F;
};

struct CrashLaunch {
    float* positions = nullptr;
    float* velocities = nullptr;
    float* velocity_commands = nullptr;
    float* motors = nullptr;
    unsigned char* armed = nullptr;
    unsigned char* crashed = nullptr;
    unsigned char* candidates = nullptr;
    std::size_t count = 0U;
    float collision_radius = 0.3F;
    bool use_grid = false;
    float cell_size = 1.0F;
    std::size_t bucket_count = 0U;
    const std::uint32_t* grid_offsets = nullptr;
    const std::uint64_t* sorted_grid_keys = nullptr;
    const DeviceObstacle* obstacles = nullptr;
    std::size_t obstacle_count = 0U;
};

struct TransitionLaunch {
    const float* positions = nullptr;
    float* targets = nullptr;
    const unsigned char* crashed = nullptr;
    const float* phase2_targets = nullptr;
    const float* final_targets = nullptr;
    const unsigned char* transition_layers = nullptr;
    const unsigned char* active = nullptr;
    const float* layer_z = nullptr;
    int* phase = nullptr;
    std::size_t count = 0U;
};

// Device evaluation of CompletionGate. Only the two result bits cross the bus;
// the full swarm state stays resident. Kind uses the numeric values of
// CompletionGateKind, and `immediate` is resolved on the host without a launch.
struct CompletionLaunch {
    const float* positions = nullptr;
    const float* targets = nullptr;
    const unsigned char* armed = nullptr;
    const unsigned char* crashed = nullptr;
    const std::uint32_t* indices = nullptr;
    std::size_t index_count = 0U;
    std::size_t count = 0U;
    int kind = 2;
    float altitude = 0.0F;
    float position_tolerance = 2.5F;
    float altitude_tolerance = 1.0F;
    bool include_unarmed = false;
    // flags[0] receives "saw an active drone", flags[1] "some active drone is
    // outside tolerance". Both are set with atomicOr, so the result does not
    // depend on thread order.
    unsigned int* flags = nullptr;
};

void launch_simulation_controller(
    const ControllerLaunch& launch, cudaStream_t stream = nullptr);
void launch_reduced_order_physics(
    const PhysicsLaunch& launch, cudaStream_t stream = nullptr);
void launch_crash_candidate_apply(
    const CrashLaunch& launch, cudaStream_t stream = nullptr);
void launch_transition_advance(
    const TransitionLaunch& launch, cudaStream_t stream = nullptr);
void launch_completion_reduction(
    const CompletionLaunch& launch, cudaStream_t stream = nullptr);

}  // namespace drone::cuda
