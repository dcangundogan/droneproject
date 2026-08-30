#include "cuda/simulation_kernels.hpp"

#include <cstdint>

namespace drone::cuda {
namespace {

constexpr int threads_per_block = 256;

__device__ std::uint32_t hash_cell(
    int x, int y, int z, std::uint32_t bucket_mask) {
    const auto ux = static_cast<std::uint32_t>(x);
    const auto uy = static_cast<std::uint32_t>(y);
    const auto uz = static_cast<std::uint32_t>(z);
    return (ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U) & bucket_mask;
}

struct Repulsion {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

__device__ __forceinline__ void accumulate_repulsion(
    const float* positions, const float* velocities,
    int i, int j, float position_x, float position_y, float position_z,
    float velocity_x, float velocity_y, float velocity_z,
    float q0, float eta, float vmax, float approach_boost,
    Repulsion& output) {
    if (i == j) return;
    const float dx = position_x - positions[j * 3];
    const float dy = position_y - positions[j * 3 + 1];
    const float dz = position_z - positions[j * 3 + 2];
    const float distance = sqrtf(dx * dx + dy * dy + dz * dz);
    if (distance >= q0) return;
    const float safe_distance = fmaxf(distance, 0.05F);
    const float inverse_distance = 1.0F / safe_distance;
    float magnitude = eta * (inverse_distance - 1.0F / q0) *
        inverse_distance * inverse_distance;
    const float radial_x = dx / safe_distance;
    const float radial_y = dy / safe_distance;
    const float radial_z = dz / safe_distance;
    float closing = (velocities[j * 3] - velocity_x) * radial_x +
        (velocities[j * 3 + 1] - velocity_y) * radial_y +
        (velocities[j * 3 + 2] - velocity_z) * radial_z;
    closing = fmaxf(closing, 0.0F);
    const float boost = fminf(closing / vmax, 1.0F);
    magnitude *= 1.0F + approach_boost * boost;
    output.x += radial_x * magnitude;
    output.y += radial_y * magnitude;
    output.z += radial_z * magnitude;
}

__global__ void simulation_controller_kernel(
    const float* __restrict__ positions,
    const float* __restrict__ velocities,
    const float* __restrict__ targets,
    const float* __restrict__ speed_limits,
    float* __restrict__ commands,
    int count,
    float vmax,
    float vmax_z,
    float q0,
    float eta,
    float approach_boost,
    float position_deadband,
    float kp,
    float max_acceleration,
    float motor_time_constant,
    bool use_grid,
    float cell_size,
    std::uint32_t bucket_mask,
    const std::uint32_t* __restrict__ offsets,
    const std::uint64_t* __restrict__ sorted_keys) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;

    const float position_x = positions[i * 3];
    const float position_y = positions[i * 3 + 1];
    const float position_z = positions[i * 3 + 2];
    const float velocity_x = velocities[i * 3];
    const float velocity_y = velocities[i * 3 + 1];
    const float velocity_z = velocities[i * 3 + 2];

    const float error_x = targets[i * 3] - position_x;
    const float error_y = targets[i * 3 + 1] - position_y;
    const float error_z = targets[i * 3 + 2] - position_z;
    const float error_magnitude = sqrtf(
        error_x * error_x + error_y * error_y + error_z * error_z);
    const float safe_magnitude = fmaxf(error_magnitude, 1.0e-6F);
    const float direction_x = error_x / safe_magnitude;
    const float direction_y = error_y / safe_magnitude;
    const float direction_z = error_z / safe_magnitude;
    const float braking_distance = fmaxf(
        error_magnitude - position_deadband, 0.0F);
    const float acceleration_lag = max_acceleration * motor_time_constant;
    const float braking_velocity = -acceleration_lag + sqrtf(
        acceleration_lag * acceleration_lag +
        2.0F * max_acceleration * braking_distance);
    const float proportional_velocity = error_magnitude * kp;
    float commanded_speed = fminf(proportional_velocity, braking_velocity);
    if (error_magnitude < position_deadband) commanded_speed = 0.0F;

    float attractive_x = direction_x * commanded_speed;
    float attractive_y = direction_y * commanded_speed;
    float attractive_z = direction_z * commanded_speed;
    const float parallel_speed = velocity_x * direction_x +
        velocity_y * direction_y + velocity_z * direction_z;
    attractive_x -= velocity_x - parallel_speed * direction_x;
    attractive_y -= velocity_y - parallel_speed * direction_y;
    attractive_z -= velocity_z - parallel_speed * direction_z;

    Repulsion repulsive;
    if (use_grid) {
        const int cell_x = __float2int_rd(position_x / cell_size);
        const int cell_y = __float2int_rd(position_y / cell_size);
        const int cell_z = __float2int_rd(position_z / cell_size);
        std::uint32_t visited[27];
        int visited_count = 0;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const std::uint32_t bucket = hash_cell(
                        cell_x + dx, cell_y + dy, cell_z + dz, bucket_mask);
                    bool duplicate = false;
                    for (int seen = 0; seen < visited_count; ++seen) {
                        duplicate = duplicate || visited[seen] == bucket;
                    }
                    if (duplicate) continue;
                    visited[visited_count++] = bucket;
                    for (std::uint32_t slot = offsets[bucket];
                         slot < offsets[bucket + 1U]; ++slot) {
                        const int candidate = static_cast<int>(
                            static_cast<std::uint32_t>(sorted_keys[slot]));
                        accumulate_repulsion(
                            positions, velocities, i, candidate,
                            position_x, position_y, position_z,
                            velocity_x, velocity_y, velocity_z,
                            q0, eta, vmax, approach_boost, repulsive);
                    }
                }
            }
        }
    } else {
        for (int j = 0; j < count; ++j) {
            accumulate_repulsion(
                positions, velocities, i, j,
                position_x, position_y, position_z,
                velocity_x, velocity_y, velocity_z,
                q0, eta, vmax, approach_boost, repulsive);
        }
    }
    const float repulsive_speed = sqrtf(
        repulsive.x * repulsive.x + repulsive.y * repulsive.y +
        repulsive.z * repulsive.z);
    if (repulsive_speed > vmax) {
        const float scale = vmax / (repulsive_speed + 0.001F);
        repulsive.x *= scale;
        repulsive.y *= scale;
        repulsive.z *= scale;
    }

    float command_x = attractive_x + repulsive.x;
    float command_y = attractive_y + repulsive.y;
    float command_z = attractive_z + repulsive.z;
    const float xy_speed = sqrtf(command_x * command_x + command_y * command_y);
    const float drone_speed_limit = fminf(
        fmaxf(speed_limits[i], 0.1F), vmax);
    const float xy_scale = fminf(
        1.0F, drone_speed_limit / (xy_speed + 0.001F));
    command_x *= xy_scale;
    command_y *= xy_scale;
    command_z = fminf(fmaxf(command_z, -vmax_z), vmax_z);
    commands[i * 3] = command_x;
    commands[i * 3 + 1] = command_y;
    commands[i * 3 + 2] = command_z;
}

__global__ void pending_physics_noop_kernel(int count) {
    const int index = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (index >= count) return;
}

int block_count(std::size_t count) {
    return static_cast<int>((count + threads_per_block - 1U) /
        threads_per_block);
}

}  // namespace

void launch_simulation_controller(
    const ControllerLaunch& launch, cudaStream_t stream) {
    if (launch.count == 0U) return;
    simulation_controller_kernel<<<
        block_count(launch.count), threads_per_block, 0, stream>>>(
        launch.buffers.positions,
        launch.buffers.velocities,
        launch.buffers.targets,
        launch.buffers.speed_limits,
        launch.buffers.velocity_commands,
        static_cast<int>(launch.count),
        launch.config.max_velocity_xy,
        launch.config.max_velocity_z,
        launch.config.avoidance_radius,
        launch.config.apf_repulsion_gain,
        launch.config.drone_approach_boost,
        launch.config.position_deadband,
        launch.config.kp,
        launch.config.max_acceleration,
        launch.config.motor_time_constant,
        launch.use_grid,
        launch.cell_size,
        static_cast<std::uint32_t>(launch.bucket_count - 1U),
        launch.grid_offsets,
        launch.sorted_grid_keys);
}

void launch_pending_physics_noop(
    std::size_t count, cudaStream_t stream) {
    if (count == 0U) return;
    pending_physics_noop_kernel<<<
        block_count(count), threads_per_block, 0, stream>>>(
        static_cast<int>(count));
}

}  // namespace drone::cuda
