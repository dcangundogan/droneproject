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

struct DeviceSdfSample {
    float distance = 0.0F;
    float normal_x = 0.0F;
    float normal_y = 0.0F;
    float normal_z = 0.0F;
};

__device__ __forceinline__ float sign_nonzero(float value) {
    return value < 0.0F ? -1.0F : 1.0F;
}

__device__ __forceinline__ DeviceSdfSample sample_device_sdf(
    const DeviceObstacle& obstacle, float x, float y, float z) {
    const float dx = x - obstacle.center_x;
    const float dy = y - obstacle.center_y;
    const float dz = z - obstacle.center_z;
    if (obstacle.type == 0) {
        const float magnitude = sqrtf(dx * dx + dy * dy + dz * dz);
        const float safe = fmaxf(magnitude, 1.0e-6F);
        return {magnitude - obstacle.radius,
                dx / safe, dy / safe, dz / safe};
    }
    if (obstacle.type == 1) {
        const float radial = sqrtf(dx * dx + dy * dy);
        const float sdf_xy = radial - obstacle.radius;
        const float sdf_z = fabsf(dz) - obstacle.half_height;
        const float outside_xy = fmaxf(sdf_xy, 0.0F);
        const float outside_z = fmaxf(sdf_z, 0.0F);
        const float outside = sqrtf(
            outside_xy * outside_xy + outside_z * outside_z);
        const float distance = outside + fminf(fmaxf(sdf_xy, sdf_z), 0.0F);
        const float safe_radial = fmaxf(radial, 1.0e-6F);
        const float radial_x = dx / safe_radial;
        const float radial_y = dy / safe_radial;
        const float axial_sign = sign_nonzero(dz);
        if (outside > 0.0F) {
            const float safe_outside = fmaxf(outside, 1.0e-6F);
            return {distance,
                    outside_xy / safe_outside * radial_x,
                    outside_xy / safe_outside * radial_y,
                    outside_z / safe_outside * axial_sign};
        }
        if (sdf_xy >= sdf_z) {
            return {distance, radial_x, radial_y, 0.0F};
        }
        return {distance, 0.0F, 0.0F, axial_sign};
    }

    const float qx = fabsf(dx) - obstacle.extent_x;
    const float qy = fabsf(dy) - obstacle.extent_y;
    const float qz = fabsf(dz) - obstacle.extent_z;
    const float px = fmaxf(qx, 0.0F);
    const float py = fmaxf(qy, 0.0F);
    const float pz = fmaxf(qz, 0.0F);
    const float outside = sqrtf(px * px + py * py + pz * pz);
    const float distance = outside + fminf(fmaxf(fmaxf(qx, qy), qz), 0.0F);
    if (outside > 0.0F) {
        const float safe = fmaxf(outside, 1.0e-6F);
        return {distance,
                px * sign_nonzero(dx) / safe,
                py * sign_nonzero(dy) / safe,
                pz * sign_nonzero(dz) / safe};
    }
    if (qx >= qy && qx >= qz) {
        return {distance, sign_nonzero(dx), 0.0F, 0.0F};
    }
    if (qy >= qz) {
        return {distance, 0.0F, sign_nonzero(dy), 0.0F};
    }
    return {distance, 0.0F, 0.0F, sign_nonzero(dz)};
}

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
    const std::uint64_t* __restrict__ sorted_keys,
    const DeviceObstacle* __restrict__ obstacles,
    int obstacle_count,
    float obstacle_avoidance_margin,
    float obstacle_repulsion_gain,
    float obstacle_tangent_gain,
    float obstacle_approach_boost,
    float obstacle_lookahead_time) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;

    const float position_x = positions[i * 3];
    const float position_y = positions[i * 3 + 1];
    const float position_z = positions[i * 3 + 2];
    const float velocity_x = velocities[i * 3];
    const float velocity_y = velocities[i * 3 + 1];
    const float velocity_z = velocities[i * 3 + 2];

    float effective_target_z = targets[i * 3 + 2];
    for (int obstacle_index = 0; obstacle_index < obstacle_count;
         ++obstacle_index) {
        const DeviceObstacle obstacle = obstacles[obstacle_index];
        const float dx = position_x - obstacle.center_x;
        const float dy = position_y - obstacle.center_y;
        float top = obstacle.center_z;
        bool in_xy = false;
        if (obstacle.type == 2) {
            top += obstacle.extent_z;
            in_xy = fabsf(dx) <= obstacle.extent_x + 2.0F &&
                fabsf(dy) <= obstacle.extent_y + 2.0F;
        } else {
            const float footprint = obstacle.radius + 2.0F;
            top += obstacle.type == 0
                ? obstacle.radius : obstacle.half_height;
            in_xy = dx * dx + dy * dy <= footprint * footprint;
        }
        if (in_xy && position_z > top) {
            effective_target_z = fmaxf(effective_target_z, top + 1.5F);
        }
    }

    const float error_x = targets[i * 3] - position_x;
    const float error_y = targets[i * 3 + 1] - position_y;
    const float error_z = effective_target_z - position_z;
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

    const float base_x = attractive_x + repulsive.x;
    const float base_y = attractive_y + repulsive.y;
    const float base_z = attractive_z + repulsive.z;
    float obstacle_x = 0.0F;
    float obstacle_y = 0.0F;
    float obstacle_z = 0.0F;
    for (int obstacle_index = 0; obstacle_index < obstacle_count;
         ++obstacle_index) {
        const DeviceObstacle obstacle = obstacles[obstacle_index];
        const DeviceSdfSample actual = sample_device_sdf(
            obstacle, position_x, position_y, position_z);
        float sdf = actual.distance;
        if (obstacle_lookahead_time > 0.0F) {
            const DeviceSdfSample lookahead = sample_device_sdf(
                obstacle,
                position_x + velocity_x * obstacle_lookahead_time,
                position_y + velocity_y * obstacle_lookahead_time,
                position_z + velocity_z * obstacle_lookahead_time);
            sdf = fminf(sdf, lookahead.distance);
        }
        if (sdf >= obstacle_avoidance_margin) continue;

        const bool inside = actual.distance < 0.0F;
        const float distance = fmaxf(sdf, 0.1F);
        float magnitude = obstacle_repulsion_gain *
            (1.0F / distance - 1.0F / obstacle_avoidance_margin) /
            (distance * distance);
        if (inside) {
            magnitude = vmax * 8.0F +
                25.0F * fmaxf(-actual.distance, 0.0F);
        }
        const float velocity_into = fmaxf(
            -(velocity_x * actual.normal_x +
              velocity_y * actual.normal_y +
              velocity_z * actual.normal_z), 0.0F);
        magnitude *= 1.0F + obstacle_approach_boost *
            fminf(velocity_into / (vmax + 0.001F), 1.0F);

        const float base_into = fmaxf(
            -(base_x * actual.normal_x + base_y * actual.normal_y +
              base_z * actual.normal_z), 0.0F);
        const float deflection = base_into + (inside ? 0.5F * vmax : 0.0F);
        const float target_dx = targets[i * 3] - position_x;
        const float target_dy = targets[i * 3 + 1] - position_y;
        const float target_dz = targets[i * 3 + 2] - position_z;
        const float target_norm = sqrtf(
            target_dx * target_dx + target_dy * target_dy +
            target_dz * target_dz);
        const float safe_target = fmaxf(target_norm, 1.0e-6F);
        const float target_direction_x = target_dx / safe_target;
        const float target_direction_y = target_dy / safe_target;
        const float target_direction_z = target_dz / safe_target;
        const float target_dot_normal =
            target_direction_x * actual.normal_x +
            target_direction_y * actual.normal_y +
            target_direction_z * actual.normal_z;
        const float target_tangent_x = target_direction_x -
            target_dot_normal * actual.normal_x;
        const float target_tangent_y = target_direction_y -
            target_dot_normal * actual.normal_y;
        const float target_tangent_z = target_direction_z -
            target_dot_normal * actual.normal_z;
        const float tangent_norm = sqrtf(
            target_tangent_x * target_tangent_x +
            target_tangent_y * target_tangent_y +
            target_tangent_z * target_tangent_z);
        const float fallback_x = -actual.normal_y;
        const float fallback_y = actual.normal_x;
        const float fallback_norm = sqrtf(
            fallback_x * fallback_x + fallback_y * fallback_y);
        const float fallback_dot_velocity =
            velocity_x * fallback_x + velocity_y * fallback_y;
        const float fallback_sign =
            fallback_dot_velocity >= 0.0F ? 1.0F : -1.0F;
        const float weight = fminf(tangent_norm / 0.1F, 1.0F);
        const float safe_tangent = fmaxf(tangent_norm, 1.0e-6F);
        const float safe_fallback = fmaxf(fallback_norm, 1.0e-6F);
        float tangent_x = weight * target_tangent_x / safe_tangent +
            (1.0F - weight) * fallback_x * fallback_sign / safe_fallback;
        float tangent_y = weight * target_tangent_y / safe_tangent +
            (1.0F - weight) * fallback_y * fallback_sign / safe_fallback;
        float tangent_z = weight * target_tangent_z / safe_tangent;
        const float combined_norm = sqrtf(
            tangent_x * tangent_x + tangent_y * tangent_y +
            tangent_z * tangent_z);
        const float safe_combined = fmaxf(combined_norm, 1.0e-6F);
        tangent_x /= safe_combined;
        tangent_y /= safe_combined;
        tangent_z /= safe_combined;
        const float proximity = fminf(fmaxf(
            1.0F - fmaxf(sdf, 0.0F) / obstacle_avoidance_margin,
            0.0F), 1.0F);
        const float tangent_magnitude = inside ? 0.0F :
            obstacle_tangent_gain * proximity * proximity * magnitude;
        const float radial_and_deflection = magnitude + deflection;
        obstacle_x += actual.normal_x * radial_and_deflection +
            tangent_x * tangent_magnitude;
        obstacle_y += actual.normal_y * radial_and_deflection +
            tangent_y * tangent_magnitude;
        obstacle_z += actual.normal_z * radial_and_deflection +
            tangent_z * tangent_magnitude;
    }

    float command_x = base_x + obstacle_x;
    float command_y = base_y + obstacle_y;
    float command_z = base_z + obstacle_z;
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

__global__ void reduced_order_physics_kernel(
    float* __restrict__ positions,
    float* __restrict__ velocities,
    float* __restrict__ roll,
    float* __restrict__ pitch,
    float* __restrict__ motors,
    float* __restrict__ battery,
    const unsigned char* __restrict__ armed,
    const float* __restrict__ commands,
    int count,
    SimulationConfig config,
    float dt) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;

    const float alpha = dt / (config.motor_time_constant + dt);
    const float max_thrust = config.max_thrust;
    const float n_max = config.max_rpm / 60.0F;
    const float diameter2 = config.prop_diameter * config.prop_diameter;
    const float diameter4 = diameter2 * diameter2;
    const float ct = (max_thrust / 4.0F) /
        (config.air_density * n_max * n_max * diameter4);
    const float rotor_radius = config.prop_diameter / 2.0F;

    const float desired_ax = (commands[i * 3] - velocities[i * 3]) * 2.0F;
    const float desired_ay =
        (commands[i * 3 + 1] - velocities[i * 3 + 1]) * 2.0F;
    const float desired_az =
        (commands[i * 3 + 2] - velocities[i * 3 + 2]) * 2.0F;
    const float force_x = config.mass * desired_ax;
    const float force_y = config.mass * desired_ay;
    const float force_z = config.mass * desired_az + config.mass * config.gravity;
    const float force_norm = sqrtf(
        force_x * force_x + force_y * force_y + force_z * force_z);
    const float thrust_scale = fminf(
        1.0F, max_thrust / (force_norm + 0.001F));
    const float target_thrust_z = armed[i] != 0U
        ? force_z * thrust_scale : 0.0F;
    const float thrust_fraction = fminf(fmaxf(
        target_thrust_z / max_thrust, 0.0F), 1.0F);
    const float target_motor = config.legacy_linear_motor_command
        ? thrust_fraction : sqrtf(thrust_fraction);
    const float current_motor = (
        motors[i * 4] + motors[i * 4 + 1] +
        motors[i * 4 + 2] + motors[i * 4 + 3]) / 4.0F;
    const float motor = fminf(fmaxf(
        (1.0F - alpha) * current_motor + alpha * target_motor,
        0.0F), 1.0F);
    motors[i * 4] = motor;
    motors[i * 4 + 1] = motor;
    motors[i * 4 + 2] = motor;
    motors[i * 4 + 3] = motor;

    const float rpm = motor * config.max_rpm;
    const float revolutions_per_second = rpm / 60.0F;
    const float thrust_per_motor = ct * config.air_density *
        revolutions_per_second * revolutions_per_second * diameter4;
    const float height = fmaxf(positions[i * 3 + 2], 0.05F);
    const float ratio = rotor_radius / (4.0F * height);
    float ground_effect = 1.0F / (1.0F - ratio * ratio);
    ground_effect = fminf(ground_effect, 1.5F);
    if (height >= 2.0F) {
        ground_effect = 1.0F;
    }
    const float thrust = 4.0F * thrust_per_motor * ground_effect;
    const float current_roll = roll[i];
    const float current_pitch = pitch[i];
    const float thrust_x = thrust * sinf(current_pitch);
    const float thrust_y = -thrust * sinf(current_roll);
    const float thrust_z = thrust * cosf(current_roll) * cosf(current_pitch);

    const float drag_x = -config.drag_coefficient * velocities[i * 3] *
        fabsf(velocities[i * 3]);
    const float drag_y = -config.drag_coefficient * velocities[i * 3 + 1] *
        fabsf(velocities[i * 3 + 1]);
    const float drag_z = -config.drag_coefficient * velocities[i * 3 + 2] *
        fabsf(velocities[i * 3 + 2]);
    velocities[i * 3] += ((thrust_x + drag_x) / config.mass) * dt;
    velocities[i * 3 + 1] += ((thrust_y + drag_y) / config.mass) * dt;
    velocities[i * 3 + 2] += (
        (thrust_z - config.mass * config.gravity + drag_z) /
        config.mass) * dt;

    const float xy_speed = sqrtf(
        velocities[i * 3] * velocities[i * 3] +
        velocities[i * 3 + 1] * velocities[i * 3 + 1]);
    const float xy_scale = fminf(
        1.0F, config.max_velocity_xy / (xy_speed + 0.001F));
    velocities[i * 3] *= xy_scale;
    velocities[i * 3 + 1] *= xy_scale;
    velocities[i * 3 + 2] = fminf(fmaxf(
        velocities[i * 3 + 2], -config.max_velocity_z),
        config.max_velocity_z);

    positions[i * 3] += velocities[i * 3] * dt;
    positions[i * 3 + 1] += velocities[i * 3 + 1] * dt;
    positions[i * 3 + 2] += velocities[i * 3 + 2] * dt;
    battery[i] = fminf(fmaxf(
        battery[i] - 0.001F * (armed[i] != 0U ? 1.0F : 0.05F),
        0.0F), 100.0F);

    if (positions[i * 3 + 2] < 0.0F) {
        positions[i * 3 + 2] = 0.0F;
        if (velocities[i * 3 + 2] < 0.0F) {
            velocities[i * 3 + 2] = 0.0F;
        }
    }

    const float target_pitch = fminf(fmaxf(
        atan2f(commands[i * 3], config.gravity), -0.5F), 0.5F);
    const float target_roll = fminf(fmaxf(
        atan2f(-commands[i * 3 + 1], config.gravity), -0.5F), 0.5F);
    roll[i] = 0.9F * roll[i] + 0.1F * target_roll;
    pitch[i] = 0.9F * pitch[i] + 0.1F * target_pitch;
}

__device__ __forceinline__ bool collision_with_candidate(
    const float* positions, const unsigned char* crashed,
    int i, int j, float radius_squared) {
    if (i == j || crashed[j] != 0U) return false;
    const float dx = positions[i * 3] - positions[j * 3];
    const float dy = positions[i * 3 + 1] - positions[j * 3 + 1];
    const float dz = positions[i * 3 + 2] - positions[j * 3 + 2];
    return dx * dx + dy * dy + dz * dz < radius_squared;
}

__global__ void crash_candidate_kernel(
    const float* __restrict__ positions,
    const unsigned char* __restrict__ crashed,
    unsigned char* __restrict__ candidates,
    int count,
    float radius_squared,
    bool use_grid,
    float cell_size,
    std::uint32_t bucket_mask,
    const std::uint32_t* __restrict__ offsets,
    const std::uint64_t* __restrict__ sorted_keys,
    const DeviceObstacle* __restrict__ obstacles,
    int obstacle_count) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count || crashed[i] != 0U) return;
    bool candidate = false;
    if (use_grid) {
        const int cell_x = __float2int_rd(positions[i * 3] / cell_size);
        const int cell_y = __float2int_rd(positions[i * 3 + 1] / cell_size);
        const int cell_z = __float2int_rd(positions[i * 3 + 2] / cell_size);
        std::uint32_t visited[27];
        int visited_count = 0;
        for (int dz = -1; dz <= 1 && !candidate; ++dz) {
            for (int dy = -1; dy <= 1 && !candidate; ++dy) {
                for (int dx = -1; dx <= 1 && !candidate; ++dx) {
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
                        const int j = static_cast<int>(
                            static_cast<std::uint32_t>(sorted_keys[slot]));
                        if (collision_with_candidate(
                                positions, crashed, i, j, radius_squared)) {
                            candidate = true;
                            break;
                        }
                    }
                }
            }
        }
    } else {
        for (int j = 0; j < count; ++j) {
            if (collision_with_candidate(
                    positions, crashed, i, j, radius_squared)) {
                candidate = true;
                break;
            }
        }
    }
    for (int obstacle_index = 0;
         obstacle_index < obstacle_count && !candidate; ++obstacle_index) {
        candidate = sample_device_sdf(
            obstacles[obstacle_index], positions[i * 3],
            positions[i * 3 + 1], positions[i * 3 + 2]).distance < 0.0F;
    }
    candidates[i] = candidate ? 1U : 0U;
}

__global__ void crash_apply_kernel(
    float* __restrict__ velocities,
    float* __restrict__ commands,
    float* __restrict__ motors,
    unsigned char* __restrict__ armed,
    unsigned char* __restrict__ crashed,
    const unsigned char* __restrict__ candidates,
    int count) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;
    if (candidates[i] != 0U && crashed[i] == 0U) {
        crashed[i] = 1U;
        armed[i] = 0U;
        motors[i * 4] = 0.0F;
        motors[i * 4 + 1] = 0.0F;
        motors[i * 4 + 2] = 0.0F;
        motors[i * 4 + 3] = 0.0F;
    }
    if (crashed[i] != 0U) {
        velocities[i * 3] = 0.0F;
        velocities[i * 3 + 1] = 0.0F;
        velocities[i * 3 + 2] = 0.0F;
        commands[i * 3] = 0.0F;
        commands[i * 3 + 1] = 0.0F;
        commands[i * 3 + 2] = 0.0F;
    }
}

__global__ void transition_advance_kernel(
    const float* positions,
    float* targets,
    const unsigned char* crashed,
    const float* phase2_targets,
    const float* final_targets,
    const unsigned char* layers,
    const unsigned char* active,
    const float* layer_z,
    int* phase,
    int count) {
    if (blockIdx.x != 0U || threadIdx.x != 0U) return;
    if (*phase == 0) return;
    if (*phase == 1) {
        for (int i = 0; i < count; ++i) {
            if (active[i] == 0U || layers[i] == 0U || crashed[i] != 0U) continue;
            if (fabsf(positions[i * 3 + 2] - layer_z[layers[i]]) > 2.0F) {
                return;
            }
        }
        for (int i = 0; i < count; ++i) {
            if (active[i] == 0U) continue;
            targets[i * 3] = phase2_targets[i * 3];
            targets[i * 3 + 1] = phase2_targets[i * 3 + 1];
            targets[i * 3 + 2] = phase2_targets[i * 3 + 2];
        }
        *phase = 2;
        return;
    }
    if (*phase == 2) {
        for (int i = 0; i < count; ++i) {
            if (active[i] == 0U || crashed[i] != 0U) continue;
            const float dx = positions[i * 3] - targets[i * 3];
            const float dy = positions[i * 3 + 1] - targets[i * 3 + 1];
            if (sqrtf(dx * dx + dy * dy) > 2.5F) return;
        }
        for (int i = 0; i < count; ++i) {
            if (active[i] == 0U) continue;
            targets[i * 3] = final_targets[i * 3];
            targets[i * 3 + 1] = final_targets[i * 3 + 1];
            targets[i * 3 + 2] = final_targets[i * 3 + 2];
        }
        *phase = 3;
        return;
    }
    for (int i = 0; i < count; ++i) {
        if (active[i] == 0U || layers[i] == 0U || crashed[i] != 0U) continue;
        if (fabsf(positions[i * 3 + 2] - final_targets[i * 3 + 2]) > 1.5F) {
            return;
        }
    }
    *phase = 0;
}

// Mirrors completion_reached() in src/control/completion_gate.cpp term for
// term. The CPU reference returns at the first out-of-tolerance drone; a
// reduction that ORs the same predicate over every active drone produces the
// identical (saw_active, reached) pair, because saw_active is already true at
// the point the CPU returns.
__global__ void completion_kernel(
    const float* __restrict__ positions,
    const float* __restrict__ targets,
    const unsigned char* __restrict__ armed,
    const unsigned char* __restrict__ crashed,
    const std::uint32_t* __restrict__ indices,
    int index_count,
    int count,
    int kind,
    float altitude,
    float position_tolerance,
    float altitude_tolerance,
    bool include_unarmed,
    unsigned int* __restrict__ flags) {
    const int entry = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (entry >= index_count) return;
    const int i = static_cast<int>(indices[entry]);
    if (i >= count || crashed[i] != 0U) return;
    if (!include_unarmed && armed[i] == 0U) return;
    atomicOr(&flags[0], 1U);

    bool outside = false;
    if (kind == 1) {
        outside = fabsf(positions[i * 3 + 2] - altitude) > altitude_tolerance;
    } else {
        const float dx = targets[i * 3] - positions[i * 3];
        const float dy = targets[i * 3 + 1] - positions[i * 3 + 1];
        outside = sqrtf(dx * dx + dy * dy) > position_tolerance ||
            fabsf(targets[i * 3 + 2] - positions[i * 3 + 2]) >
                altitude_tolerance;
    }
    if (outside) atomicOr(&flags[1], 1U);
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
        launch.sorted_grid_keys,
        launch.obstacles,
        static_cast<int>(launch.obstacle_count),
        launch.config.obstacle_avoidance_margin,
        launch.config.obstacle_repulsion_gain,
        launch.config.obstacle_tangent_gain,
        launch.config.obstacle_approach_boost,
        launch.config.obstacle_lookahead_time);
}

void launch_reduced_order_physics(
    const PhysicsLaunch& launch, cudaStream_t stream) {
    if (launch.count == 0U) return;
    reduced_order_physics_kernel<<<
        block_count(launch.count), threads_per_block, 0, stream>>>(
        launch.positions,
        launch.velocities,
        launch.roll,
        launch.pitch,
        launch.motors,
        launch.battery,
        launch.armed,
        launch.velocity_commands,
        static_cast<int>(launch.count),
        launch.config,
        launch.dt);
}

void launch_crash_candidate_apply(
    const CrashLaunch& launch, cudaStream_t stream) {
    if (launch.count == 0U) return;
    crash_candidate_kernel<<<
        block_count(launch.count), threads_per_block, 0, stream>>>(
        launch.positions, launch.crashed, launch.candidates,
        static_cast<int>(launch.count),
        launch.collision_radius * launch.collision_radius,
        launch.use_grid, launch.cell_size,
        static_cast<std::uint32_t>(launch.bucket_count - 1U),
        launch.grid_offsets, launch.sorted_grid_keys,
        launch.obstacles, static_cast<int>(launch.obstacle_count));
    crash_apply_kernel<<<
        block_count(launch.count), threads_per_block, 0, stream>>>(
        launch.velocities, launch.velocity_commands, launch.motors,
        launch.armed, launch.crashed, launch.candidates,
        static_cast<int>(launch.count));
}

void launch_transition_advance(
    const TransitionLaunch& launch, cudaStream_t stream) {
    if (launch.count == 0U) return;
    transition_advance_kernel<<<1, 1, 0, stream>>>(
        launch.positions, launch.targets, launch.crashed,
        launch.phase2_targets, launch.final_targets,
        launch.transition_layers, launch.active, launch.layer_z,
        launch.phase, static_cast<int>(launch.count));
}

void launch_completion_reduction(
    const CompletionLaunch& launch, cudaStream_t stream) {
    if (launch.index_count == 0U) return;
    completion_kernel<<<
        block_count(launch.index_count), threads_per_block, 0, stream>>>(
        launch.positions, launch.targets, launch.armed, launch.crashed,
        launch.indices, static_cast<int>(launch.index_count),
        static_cast<int>(launch.count), launch.kind, launch.altitude,
        launch.position_tolerance, launch.altitude_tolerance,
        launch.include_unarmed, launch.flags);
}

}  // namespace drone::cuda
