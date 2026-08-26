#pragma once

#include <cstddef>
#include <cstdint>

namespace drone {

struct SimulationConfig {
    std::size_t num_drones = 25;
    // Seed for the simplified backend workload. Seed 42 preserves the pinned
    // NumPy PCG64 initialization used by existing benchmark evidence.
    std::uint64_t benchmark_seed = 42U;
    float physics_dt = 0.004F;
    float gravity = 9.81F;
    float air_density = 1.225F;
    float max_rpm = 10000.0F;
    float mass = 1.5F;
    float arm_length = 0.2F;
    float prop_diameter = 0.254F;

    // A 40 N limit gives enough vertical reserve while tilted. At the old
    // 20 N limit, a 28.6 degree tilt left less vertical thrust than gravity
    // plus drag and caused drones to descend during horizontal flight.
    float max_thrust = 40.0F;
    float motor_time_constant = 0.05F;
    float drag_coefficient = 0.5F;
    float max_velocity_xy = 5.0F;
    float max_velocity_z = 6.0F;
    float max_acceleration = 10.0F;
    float collision_radius = 0.3F;
    float avoidance_radius = 6.0F;
    float avoidance_strength = 1.0F;
    float apf_repulsion_gain = 20.0F;

    // Closing-rate boost acts only on approaching pairs. It makes radial
    // braking engage earlier without consuming velocity on a tangent term.
    float drone_approach_boost = 1.5F;
    float position_deadband = 0.15F;
    float kp = 1.0F;
    float timescale = 1.0F;
    bool enable_sensors = true;
    float gps_noise_std = 0.0F;
    float gps_update_rate = 10.0F;
    float imu_noise_std = 0.0F;

    // Obstacle APF uses a surface margin, modest radial gain, tangential
    // steering to escape local minima, and extra gain only while approaching.
    float obstacle_avoidance_margin = 5.0F;
    float obstacle_repulsion_gain = 35.0F;
    float obstacle_tangent_gain = 8.0F;
    float obstacle_approach_boost = 3.5F;

    // Look ahead at current velocity, but gate the strong eviction force on
    // present-time penetration so predicted intersections do not cause kicks.
    float obstacle_lookahead_time = 0.4F;
};

}  // namespace drone
