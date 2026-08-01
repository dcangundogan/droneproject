#include "sim/controller.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

void ControllerCpu::compute(
    const SwarmState& state, VelocityCommands& output, float dt
) const {
    (void)dt;
    const float vmax = config_.max_velocity_xy;
    const float q0 = config_.avoidance_radius;
    const float eta = config_.apf_repulsion_gain;

    for (std::size_t i = 0; i < state.size(); ++i) {
        const float error_x = state.target_x[i] - state.x[i];
        const float error_y = state.target_y[i] - state.y[i];
        const float error_z = state.target_z[i] - state.z[i];
        const float error_magnitude = std::sqrt(
            error_x * error_x + error_y * error_y + error_z * error_z
        );
        const float safe_magnitude = std::max(error_magnitude, 1.0e-6F);
        const float direction_x = error_x / safe_magnitude;
        const float direction_y = error_y / safe_magnitude;
        const float direction_z = error_z / safe_magnitude;
        const float braking_distance = std::max(
            error_magnitude - config_.position_deadband, 0.0F
        );
        const float acceleration_lag = config_.max_acceleration *
            config_.motor_time_constant;
        const float braking_velocity = -acceleration_lag + std::sqrt(
            acceleration_lag * acceleration_lag +
            2.0F * config_.max_acceleration * braking_distance
        );
        const float proportional_velocity = error_magnitude * config_.kp;
        float commanded_speed = std::min(proportional_velocity, braking_velocity);
        if (error_magnitude < config_.position_deadband) {
            commanded_speed = 0.0F;
        }

        float attractive_x = direction_x * commanded_speed;
        float attractive_y = direction_y * commanded_speed;
        float attractive_z = direction_z * commanded_speed;
        const float parallel_speed = state.vx[i] * direction_x +
            state.vy[i] * direction_y + state.vz[i] * direction_z;
        attractive_x -= state.vx[i] - parallel_speed * direction_x;
        attractive_y -= state.vy[i] - parallel_speed * direction_y;
        attractive_z -= state.vz[i] - parallel_speed * direction_z;

        float repulsive_x = 0.0F;
        float repulsive_y = 0.0F;
        float repulsive_z = 0.0F;
        for (std::size_t j = 0; j < state.size(); ++j) {
            if (i == j) {
                continue;
            }
            const float dx = state.x[i] - state.x[j];
            const float dy = state.y[i] - state.y[j];
            const float dz = state.z[i] - state.z[j];
            const float distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (distance >= q0) {
                continue;
            }
            const float safe_distance = std::max(distance, 0.05F);
            const float inverse_distance = 1.0F / safe_distance;
            float magnitude = eta * (inverse_distance - 1.0F / q0) *
                inverse_distance * inverse_distance;
            const float radial_x = dx / safe_distance;
            const float radial_y = dy / safe_distance;
            const float radial_z = dz / safe_distance;
            float closing = (state.vx[j] - state.vx[i]) * radial_x +
                (state.vy[j] - state.vy[i]) * radial_y +
                (state.vz[j] - state.vz[i]) * radial_z;
            closing = std::max(closing, 0.0F);
            const float boost = std::min(closing / vmax, 1.0F);
            magnitude *= 1.0F + config_.drone_approach_boost * boost;
            repulsive_x += radial_x * magnitude;
            repulsive_y += radial_y * magnitude;
            repulsive_z += radial_z * magnitude;
        }
        const float repulsive_speed = std::sqrt(
            repulsive_x * repulsive_x + repulsive_y * repulsive_y +
            repulsive_z * repulsive_z
        );
        if (repulsive_speed > vmax) {
            const float scale = vmax / (repulsive_speed + 0.001F);
            repulsive_x *= scale;
            repulsive_y *= scale;
            repulsive_z *= scale;
        }

        float command_x = attractive_x + repulsive_x;
        float command_y = attractive_y + repulsive_y;
        float command_z = attractive_z + repulsive_z;
        const float xy_speed = std::sqrt(command_x * command_x + command_y * command_y);
        const float xy_scale = std::min(
            1.0F, config_.max_velocity_xy / (xy_speed + 0.001F)
        );
        command_x *= xy_scale;
        command_y *= xy_scale;
        command_z = std::clamp(
            command_z, -config_.max_velocity_z, config_.max_velocity_z
        );
        output.x[i] = command_x;
        output.y[i] = command_y;
        output.z[i] = command_z;
    }
}

}  // namespace drone
