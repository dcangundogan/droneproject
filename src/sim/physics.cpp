#include "sim/physics.hpp"

#include <algorithm>
#include <cmath>
#include <ranges>

namespace drone {

PhysicsEngine::PhysicsEngine(const SimulationConfig& config) : config_(config) {
    reset(config.num_drones);
}

void PhysicsEngine::reset(std::size_t count) {
    config_.num_drones = count;
    state_.resize(count);
    commands_.resize(count);
    std::ranges::fill(state_.x, 0.0F);
    std::ranges::fill(state_.y, 0.0F);
    std::ranges::fill(state_.z, 0.0F);
    std::ranges::fill(state_.vx, 0.0F);
    std::ranges::fill(state_.vy, 0.0F);
    std::ranges::fill(state_.vz, 0.0F);
    std::ranges::fill(state_.roll, 0.0F);
    std::ranges::fill(state_.pitch, 0.0F);
    std::ranges::fill(state_.yaw, 0.0F);
    std::ranges::fill(state_.motor_0, 0.0F);
    std::ranges::fill(state_.motor_1, 0.0F);
    std::ranges::fill(state_.motor_2, 0.0F);
    std::ranges::fill(state_.motor_3, 0.0F);
    std::ranges::fill(state_.target_x, 0.0F);
    std::ranges::fill(state_.target_y, 0.0F);
    std::ranges::fill(state_.target_z, 0.0F);
    std::ranges::fill(state_.battery, 100.0F);
    std::ranges::fill(state_.health, 100.0F);
    std::ranges::fill(state_.armed, static_cast<unsigned char>(0));
    std::ranges::fill(state_.crashed, static_cast<unsigned char>(0));
    std::ranges::fill(commands_.x, 0.0F);
    std::ranges::fill(commands_.y, 0.0F);
    std::ranges::fill(commands_.z, 0.0F);
}

void PhysicsEngine::arm_all() noexcept {
    std::ranges::fill(state_.armed, static_cast<unsigned char>(1));
}

void PhysicsEngine::disarm_all() noexcept {
    std::ranges::fill(state_.armed, static_cast<unsigned char>(0));
    std::ranges::fill(state_.motor_0, 0.0F);
    std::ranges::fill(state_.motor_1, 0.0F);
    std::ranges::fill(state_.motor_2, 0.0F);
    std::ranges::fill(state_.motor_3, 0.0F);
}

void PhysicsEngine::step(float dt) {
    const float alpha = dt / (config_.motor_time_constant + dt);
    const float max_thrust = config_.max_thrust;
    const float n_max = config_.max_rpm / 60.0F;
    const float diameter2 = config_.prop_diameter * config_.prop_diameter;
    const float diameter4 = diameter2 * diameter2;
    const float ct = (max_thrust / 4.0F) /
        (config_.air_density * n_max * n_max * diameter4);
    const float rotor_radius = config_.prop_diameter / 2.0F;

    for (std::size_t i = 0; i < state_.size(); ++i) {
        const float desired_ax = (commands_.x[i] - state_.vx[i]) * 2.0F;
        const float desired_ay = (commands_.y[i] - state_.vy[i]) * 2.0F;
        const float desired_az = (commands_.z[i] - state_.vz[i]) * 2.0F;
        const float force_x = config_.mass * desired_ax;
        const float force_y = config_.mass * desired_ay;
        const float force_z = config_.mass * desired_az + config_.mass * config_.gravity;
        const float force_norm = std::sqrt(
            force_x * force_x + force_y * force_y + force_z * force_z
        );
        const float thrust_scale = std::min(1.0F, max_thrust / (force_norm + 0.001F));
        const float target_thrust_z = state_.armed[i] != 0U ? force_z * thrust_scale : 0.0F;
        const float thrust_fraction = std::clamp(target_thrust_z / max_thrust, 0.0F, 1.0F);
        const float target_motor = config_.legacy_linear_motor_command
            ? thrust_fraction : std::sqrt(thrust_fraction);
        const float current_motor = (
            state_.motor_0[i] + state_.motor_1[i] +
            state_.motor_2[i] + state_.motor_3[i]
        ) / 4.0F;
        const float motor = std::clamp(
            (1.0F - alpha) * current_motor + alpha * target_motor,
            0.0F, 1.0F
        );
        state_.motor_0[i] = motor;
        state_.motor_1[i] = motor;
        state_.motor_2[i] = motor;
        state_.motor_3[i] = motor;

        const float rpm = motor * config_.max_rpm;
        const float revolutions_per_second = rpm / 60.0F;
        const float thrust_per_motor = ct * config_.air_density *
            revolutions_per_second * revolutions_per_second * diameter4;
        const float height = std::max(state_.z[i], 0.05F);
        const float ratio = rotor_radius / (4.0F * height);
        float ground_effect = 1.0F / (1.0F - ratio * ratio);
        ground_effect = std::min(ground_effect, 1.5F);
        if (height >= 2.0F) {
            ground_effect = 1.0F;
        }
        const float thrust = 4.0F * thrust_per_motor * ground_effect;
        const float roll = state_.roll[i];
        const float pitch = state_.pitch[i];
        const float thrust_x = thrust * std::sin(pitch);
        const float thrust_y = -thrust * std::sin(roll);
        const float thrust_z = thrust * std::cos(roll) * std::cos(pitch);

        const float drag_x = -config_.drag_coefficient * state_.vx[i] * std::abs(state_.vx[i]);
        const float drag_y = -config_.drag_coefficient * state_.vy[i] * std::abs(state_.vy[i]);
        const float drag_z = -config_.drag_coefficient * state_.vz[i] * std::abs(state_.vz[i]);
        state_.vx[i] += ((thrust_x + drag_x) / config_.mass) * dt;
        state_.vy[i] += ((thrust_y + drag_y) / config_.mass) * dt;
        state_.vz[i] += ((thrust_z - config_.mass * config_.gravity + drag_z) /
                         config_.mass) * dt;

        const float xy_speed = std::sqrt(
            state_.vx[i] * state_.vx[i] + state_.vy[i] * state_.vy[i]
        );
        const float xy_scale = std::min(
            1.0F, config_.max_velocity_xy / (xy_speed + 0.001F)
        );
        state_.vx[i] *= xy_scale;
        state_.vy[i] *= xy_scale;
        state_.vz[i] = std::clamp(
            state_.vz[i], -config_.max_velocity_z, config_.max_velocity_z
        );

        state_.x[i] += state_.vx[i] * dt;
        state_.y[i] += state_.vy[i] * dt;
        state_.z[i] += state_.vz[i] * dt;
        state_.battery[i] = std::clamp(
            state_.battery[i] - 0.001F * (state_.armed[i] != 0U ? 1.0F : 0.05F),
            0.0F, 100.0F
        );

        if (state_.z[i] < 0.0F) {
            state_.z[i] = 0.0F;
            if (state_.vz[i] < 0.0F) {
                state_.vz[i] = 0.0F;
            }
        }

        const float target_pitch = std::clamp(
            std::atan2(commands_.x[i], config_.gravity), -0.5F, 0.5F
        );
        const float target_roll = std::clamp(
            std::atan2(-commands_.y[i], config_.gravity), -0.5F, 0.5F
        );
        state_.roll[i] = 0.9F * state_.roll[i] + 0.1F * target_roll;
        state_.pitch[i] = 0.9F * state_.pitch[i] + 0.1F * target_pitch;
    }
}

}  // namespace drone
