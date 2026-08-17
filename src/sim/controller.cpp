#include "sim/controller.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

void ControllerCpu::set_obstacles(std::span<const Obstacle> obstacles) {
    obstacles_.assign(obstacles.begin(), obstacles.end());
}

void ControllerCpu::compute(
    const SwarmState& state, VelocityCommands& output, float dt,
    std::span<const float> speed_limits
) const {
    (void)dt;
    const float vmax = config_.max_velocity_xy;
    const float q0 = config_.avoidance_radius;
    const float eta = config_.apf_repulsion_gain;
    if (neighbor_search_ == NeighborSearch::spatial_grid) {
        grid_.build(state);
    }

    for (std::size_t i = 0; i < state.size(); ++i) {
        float effective_target_z = state.target_z[i];
        for (const auto& obstacle : obstacles_) {
            const float dx = state.x[i] - obstacle.center.x;
            const float dy = state.y[i] - obstacle.center.y;
            float top = obstacle.center.z;
            bool in_xy = false;
            if (obstacle.type == ObstacleType::box) {
                top += obstacle.extents.z;
                in_xy = std::abs(dx) <= obstacle.extents.x + 2.0F &&
                    std::abs(dy) <= obstacle.extents.y + 2.0F;
            } else {
                const float footprint = obstacle.radius + 2.0F;
                top += obstacle.type == ObstacleType::sphere
                    ? obstacle.radius
                    : obstacle.half_height;
                in_xy = dx * dx + dy * dy <= footprint * footprint;
            }
            if (in_xy && state.z[i] > top) {
                effective_target_z = std::max(effective_target_z, top + 1.5F);
            }
        }

        const float error_x = state.target_x[i] - state.x[i];
        const float error_y = state.target_y[i] - state.y[i];
        const float error_z = effective_target_z - state.z[i];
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
        const auto accumulate_repulsion = [&](std::size_t j) {
            if (i == j) {
                return;
            }
            const float dx = state.x[i] - state.x[j];
            const float dy = state.y[i] - state.y[j];
            const float dz = state.z[i] - state.z[j];
            const float distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (distance >= q0) {
                return;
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
        };
        if (neighbor_search_ == NeighborSearch::spatial_grid) {
            grid_.for_each_candidate(state, i, accumulate_repulsion);
        } else {
            for (std::size_t j = 0; j < state.size(); ++j) {
                accumulate_repulsion(j);
            }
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

        const float base_x = attractive_x + repulsive_x;
        const float base_y = attractive_y + repulsive_y;
        const float base_z = attractive_z + repulsive_z;
        float obstacle_x = 0.0F;
        float obstacle_y = 0.0F;
        float obstacle_z = 0.0F;
        for (const auto& obstacle : obstacles_) {
            const Vec3 position{state.x[i], state.y[i], state.z[i]};
            const Vec3 lookahead{
                state.x[i] + state.vx[i] * config_.obstacle_lookahead_time,
                state.y[i] + state.vy[i] * config_.obstacle_lookahead_time,
                state.z[i] + state.vz[i] * config_.obstacle_lookahead_time,
            };
            const auto actual = sample_sdf(obstacle, position);
            float sdf = actual.distance;
            if (config_.obstacle_lookahead_time > 0.0F) {
                sdf = std::min(sdf, sample_sdf(obstacle, lookahead).distance);
            }
            if (sdf >= config_.obstacle_avoidance_margin) {
                continue;
            }

            const bool inside = actual.distance < 0.0F;
            const float distance = std::max(sdf, 0.1F);
            float magnitude = config_.obstacle_repulsion_gain *
                (1.0F / distance - 1.0F / config_.obstacle_avoidance_margin) /
                (distance * distance);
            if (inside) {
                magnitude = vmax * 8.0F +
                    25.0F * std::max(-actual.distance, 0.0F);
            }
            const float velocity_into = std::max(
                -(state.vx[i] * actual.normal.x +
                  state.vy[i] * actual.normal.y +
                  state.vz[i] * actual.normal.z),
                0.0F
            );
            magnitude *= 1.0F + config_.obstacle_approach_boost *
                std::min(velocity_into / (vmax + 0.001F), 1.0F);

            const float base_into = std::max(
                -(base_x * actual.normal.x + base_y * actual.normal.y +
                  base_z * actual.normal.z),
                0.0F
            );
            const float deflection = base_into + (inside ? 0.5F * vmax : 0.0F);

            const float target_dx = state.target_x[i] - state.x[i];
            const float target_dy = state.target_y[i] - state.y[i];
            const float target_dz = state.target_z[i] - state.z[i];
            const float target_norm = std::sqrt(
                target_dx * target_dx + target_dy * target_dy +
                target_dz * target_dz
            );
            const float safe_target = std::max(target_norm, 1.0e-6F);
            const Vec3 target_direction{
                target_dx / safe_target,
                target_dy / safe_target,
                target_dz / safe_target,
            };
            const float target_dot_normal =
                target_direction.x * actual.normal.x +
                target_direction.y * actual.normal.y +
                target_direction.z * actual.normal.z;
            Vec3 target_tangent{
                target_direction.x - target_dot_normal * actual.normal.x,
                target_direction.y - target_dot_normal * actual.normal.y,
                target_direction.z - target_dot_normal * actual.normal.z,
            };
            const float tangent_norm = std::sqrt(
                target_tangent.x * target_tangent.x +
                target_tangent.y * target_tangent.y +
                target_tangent.z * target_tangent.z
            );
            const Vec3 fallback{-actual.normal.y, actual.normal.x, 0.0F};
            const float fallback_norm = std::sqrt(
                fallback.x * fallback.x + fallback.y * fallback.y
            );
            const float fallback_dot_velocity =
                state.vx[i] * fallback.x + state.vy[i] * fallback.y;
            const float fallback_sign = fallback_dot_velocity >= 0.0F ? 1.0F : -1.0F;
            const float weight = std::min(tangent_norm / 0.1F, 1.0F);
            const float safe_tangent = std::max(tangent_norm, 1.0e-6F);
            const float safe_fallback = std::max(fallback_norm, 1.0e-6F);
            Vec3 tangent{
                weight * target_tangent.x / safe_tangent +
                    (1.0F - weight) * fallback.x * fallback_sign / safe_fallback,
                weight * target_tangent.y / safe_tangent +
                    (1.0F - weight) * fallback.y * fallback_sign / safe_fallback,
                weight * target_tangent.z / safe_tangent,
            };
            const float combined_norm = std::sqrt(
                tangent.x * tangent.x + tangent.y * tangent.y + tangent.z * tangent.z
            );
            const float safe_combined = std::max(combined_norm, 1.0e-6F);
            tangent.x /= safe_combined;
            tangent.y /= safe_combined;
            tangent.z /= safe_combined;
            const float proximity = std::clamp(
                1.0F - std::max(sdf, 0.0F) /
                    config_.obstacle_avoidance_margin,
                0.0F, 1.0F
            );
            const float tangent_magnitude = inside ? 0.0F :
                config_.obstacle_tangent_gain * proximity * proximity * magnitude;
            const float radial_and_deflection = magnitude + deflection;
            obstacle_x += actual.normal.x * radial_and_deflection +
                tangent.x * tangent_magnitude;
            obstacle_y += actual.normal.y * radial_and_deflection +
                tangent.y * tangent_magnitude;
            obstacle_z += actual.normal.z * radial_and_deflection +
                tangent.z * tangent_magnitude;
        }

        float command_x = base_x + obstacle_x;
        float command_y = base_y + obstacle_y;
        float command_z = base_z + obstacle_z;
        const float xy_speed = std::sqrt(command_x * command_x + command_y * command_y);
        const float drone_speed_limit = speed_limits.size() == state.size()
            ? std::clamp(speed_limits[i], 0.1F, config_.max_velocity_xy)
            : config_.max_velocity_xy;
        const float xy_scale = std::min(
            1.0F, drone_speed_limit / (xy_speed + 0.001F));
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
