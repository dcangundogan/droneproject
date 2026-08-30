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

void launch_simulation_controller(
    const ControllerLaunch& launch, cudaStream_t stream = nullptr);
void launch_reduced_order_physics(
    const PhysicsLaunch& launch, cudaStream_t stream = nullptr);

}  // namespace drone::cuda
