#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "core/backend.hpp"
#include "core/ablation.hpp"
#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/controller.hpp"
#include "sim/control_surface.hpp"
#include "sim/obstacles.hpp"
#include "sim/physics.hpp"
#include "sim/spatial_grid.hpp"
#include "sim/simulation_backend.hpp"

namespace drone {

class Simulation : public ISwarmControl {
public:
    explicit Simulation(
        std::size_t count,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid,
        std::uint64_t seed = 42U,
        ControllerAblation ablation = ControllerAblation::apf_full
    );
    Simulation(
        std::size_t count,
        BackendKind backend,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid,
        std::uint64_t seed = 42U,
        ControllerAblation ablation = ControllerAblation::apf_full
    );

    void reset();
    // P4 density axis. Zero keeps the shipped automatic spacing; a positive
    // value replaces automatic spacing without changing explicit commands.
    void set_formation_spacing_override(float spacing) noexcept {
        formation_spacing_override_ = spacing > 0.0F ? spacing : 0.0F;
    }
    [[nodiscard]] float formation_spacing_override() const noexcept {
        return formation_spacing_override_;
    }
    // Reproduces the retired Python oracle's motor command for golden-trace
    // comparison. CPU only; throws on a CUDA simulation.
    void use_legacy_linear_motor_command();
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
    void takeoff(
        std::span<const std::size_t> indices, float altitude) override;
    void land(std::span<const std::size_t> indices) override;
    void hold_position(std::span<const std::size_t> indices) override;
    void set_waypoint(
        std::span<const std::size_t> indices,
        float x, float y, float z) override;
    void set_altitude(
        std::span<const std::size_t> indices, float altitude) override;
    void set_speed_limit(
        std::span<const std::size_t> indices, float speed) override;
    void return_home(std::span<const std::size_t> indices) override;
    void set_formation(
        std::span<const std::size_t> indices, FormationKind formation,
        float parameter = 0.0F) override;
    void detect_crashes() noexcept;
    void step();

    [[nodiscard]] const SwarmState& state() const noexcept { return physics_.state(); }
    [[nodiscard]] SwarmState& mutable_state() noexcept { return physics_.state(); }
    [[nodiscard]] float time() const noexcept { return time_; }
    [[nodiscard]] const SimulationConfig& config() const noexcept {
        return config_;
    }
    [[nodiscard]] SwarmState synchronized_state() const;
    // Non-blocking operational readback. On the CPU model the state is already
    // resident, so the trio resolves immediately against it; on CUDA it drives
    // the backend's double-buffered pinned copies.
    void begin_state_readback();
    [[nodiscard]] bool state_readback_ready() const noexcept;
    [[nodiscard]] const SwarmState& finish_state_readback();
    [[nodiscard]] const SwarmState* latest_snapshot() const noexcept;
    [[nodiscard]] ControlGenerations control_generations_for_test() const noexcept {
        return control_generations_;
    }
    [[nodiscard]] std::size_t drone_count() const noexcept override {
        return state().size();
    }
    [[nodiscard]] CompletionResult completion(
        std::span<const std::size_t> indices,
        const CompletionGate& gate) override;
    [[nodiscard]] TransitionPhase transition_phase() const noexcept override {
        return transition_phase_;
    }
    [[nodiscard]] double simulation_time() const noexcept override {
        return static_cast<double>(time_);
    }
    [[nodiscard]] std::optional<DeviceSwarmView> device_state() const noexcept {
        return simulation_backend_ != nullptr
            ? simulation_backend_->device_state()
            : std::nullopt;
    }
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept {
        return obstacles_;
    }
    [[nodiscard]] std::uint64_t obstacle_generation() const noexcept {
        return obstacle_generation_;
    }
    [[nodiscard]] float speed_limit(std::size_t index) const noexcept {
        return index < speed_limit_.size() ? speed_limit_[index] : 0.0F;
    }

private:
    [[nodiscard]] SwarmState& synchronized_control_state();
    void publish_control_updates();
    void mark_targets_changed() noexcept { ++control_generations_.target; }
    void mark_speed_changed() noexcept { ++control_generations_.speed; }
    void mark_transition_changed() noexcept {
        ++control_generations_.target;
        ++control_generations_.transition;
    }
    void install_transition(std::span<const Vec3> slots);
    void install_transition(
        std::span<const Vec3> slots,
        std::span<const std::size_t> indices);
    void install_helix_transition(std::span<const Vec3> slots);
    void install_helix_transition(
        std::span<const Vec3> slots,
        std::span<const std::size_t> indices);
    void advance_transition() noexcept;
    [[nodiscard]] bool spawn_blocked(float x, float y) const noexcept;

    SimulationConfig config_;
    BackendKind backend_kind_ = BackendKind::cpu_parallel;
    std::unique_ptr<ISimulationBackend> simulation_backend_;
    std::uint64_t seed_ = 42U;
    PhysicsEngine physics_;
    ControllerCpu controller_;
    NeighborSearch neighbor_search_;
    SpatialGridCpu crash_grid_;
    std::vector<Obstacle> obstacles_;
    std::uint64_t obstacle_generation_ = 0;
    ControlGenerations control_generations_{};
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
    StateBuffer<float> cruise_altitudes_;
    StateBuffer<float> speed_limit_;
    StateBuffer<float> home_x_;
    StateBuffer<float> home_y_;
    StateBuffer<float> home_z_;
    std::vector<std::size_t> transition_indices_;
    std::array<float, 4> layer_z_{};
    TransitionPhase transition_phase_ = TransitionPhase::none;
    float formation_center_x_ = 0.0F;
    float formation_center_y_ = 0.0F;
    float formation_center_z_ = 0.1F;
    float cruise_altitude_ = 50.0F;
    float formation_spacing_override_ = 0.0F;
    float control_dt_ = 0.02F;
    float time_ = 0.0F;
};

}  // namespace drone
