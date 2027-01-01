#pragma once

#include <cstddef>
#include <cstdint>

namespace drone {

struct SimulationConfig {
    std::size_t num_drones = 25;
    // Seed for the simplified ISwarmBackend benchmark workload. Seed 42 retains
    // the pinned NumPy PCG64 initialization used by existing benchmark evidence.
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
    // Thrust is quadratic in rotor speed, so the normalised motor command is the
    // square root of the normalised thrust demand. The retired Python oracle
    // used the demand directly, which under-produces thrust and leaves an armed
    // vehicle hovering about 3.18 m below its commanded altitude. Set this only
    // to compare against the pinned golden traces.
    bool legacy_linear_motor_command = false;
    float motor_time_constant = 0.05F;
    float drag_coefficient = 0.5F;
    float max_velocity_xy = 5.0F;
    float max_velocity_z = 6.0F;
    float max_acceleration = 10.0F;
    // Legacy crash trigger, compared centre-to-centre and NOT doubled: the
    // 0.3 m value is the whole pair threshold in src/sim/crash.cpp. It is
    // smaller than the configuration-derived contact threshold
    // (2 * (arm_length + prop_diameter / 2) = 0.654 m), so it undercounts
    // geometry-derived contacts. The value is pinned to keep the golden-trace
    // fixtures valid. See docs/collision-model.md.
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

    // No sensor or estimation layer is modelled. The controller consumes exact
    // simulation state, so results carry no measurement noise, quantization,
    // or estimation delay. The retired oracle's sensor fields were removed
    // because nothing in this code base ever read them; historical
    // golden-fixture JSON metadata still records their oracle-side values.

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
