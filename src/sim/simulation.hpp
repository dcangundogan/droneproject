#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "core/backend.hpp"
#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/controller.hpp"
#include "sim/obstacles.hpp"
#include "sim/physics.hpp"
#include "sim/spatial_grid.hpp"

namespace drone {

class Simulation {
public:
    enum class TransitionPhase {
        none,
        elevate,
        move,
        descend,
    };

    explicit Simulation(
        std::size_t count,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid
    );

    void reset();
    void takeoff(float altitude);
    void land();
    void set_waypoint(float x, float y, float z);
    void set_obstacles(std::vector<Obstacle> obstacles);
    void formation_grid(float spacing = 0.0F);
    void formation_circle(float radius = 10.0F);
    void formation_v(float spacing = 0.0F);
    void formation_column(float spacing = 0.0F);
    void formation_arrow(float spacing = 0.0F);
    void formation_helix();
    void formation_rings(float spacing = 0.0F);
    void detect_crashes() noexcept;
    void step();

    [[nodiscard]] const SwarmState& state() const noexcept { return physics_.state(); }
    [[nodiscard]] SwarmState& mutable_state() noexcept { return physics_.state(); }
    [[nodiscard]] float time() const noexcept { return time_; }
    [[nodiscard]] TransitionPhase transition_phase() const noexcept {
        return transition_phase_;
    }
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept {
        return obstacles_;
    }
    [[nodiscard]] std::uint64_t obstacle_generation() const noexcept {
        return obstacle_generation_;
    }

private:
    void install_transition(std::span<const Vec3> slots);
    void install_helix_transition(std::span<const Vec3> slots);
    void advance_transition() noexcept;
    [[nodiscard]] bool spawn_blocked(float x, float y) const noexcept;

    SimulationConfig config_;
    PhysicsEngine physics_;
    ControllerCpu controller_;
    NeighborSearch neighbor_search_;
    SpatialGridCpu crash_grid_;
    std::vector<Obstacle> obstacles_;
    std::uint64_t obstacle_generation_ = 0;
    StateBuffer<float> offset_x_;
    StateBuffer<float> offset_y_;
    StateBuffer<float> offset_z_;
    StateBuffer<float> phase2_x_;
    StateBuffer<float> phase2_y_;
    StateBuffer<float> phase2_z_;
    StateBuffer<float> final_x_;
    StateBuffer<float> final_y_;
    StateBuffer<float> final_z_;
    StateBuffer<unsigned char> transition_layer_;
    StateBuffer<unsigned char> crash_candidate_;
    std::array<float, 4> layer_z_{};
    TransitionPhase transition_phase_ = TransitionPhase::none;
    float formation_center_x_ = 0.0F;
    float formation_center_y_ = 0.0F;
    float formation_center_z_ = 0.1F;
    float cruise_altitude_ = 50.0F;
    float control_dt_ = 0.02F;
    float time_ = 0.0F;
};

}  // namespace drone
