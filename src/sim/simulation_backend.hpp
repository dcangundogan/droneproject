#pragma once

#include "control/completion_gate.hpp"
#include "core/backend.hpp"
#include "core/state.hpp"
#include "sim/obstacles.hpp"
#include "sim/control_surface.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace drone {

struct SimulationStepInput {
    std::span<const float> speed_limits;
    std::span<const Obstacle> obstacles;
    float control_dt = 0.02F;
    float physics_dt = 0.004F;
    std::size_t physics_substeps = 5;
};

struct ControlGenerations {
    std::uint64_t target = 0U;
    std::uint64_t speed = 0U;
    std::uint64_t transition = 0U;
    std::uint64_t obstacle = 0U;
};

struct ControlUpdate {
    const SwarmState* state = nullptr;
    std::span<const float> speed_limits;
    std::span<const float> phase2_x;
    std::span<const float> phase2_y;
    std::span<const float> phase2_z;
    std::span<const float> final_x;
    std::span<const float> final_y;
    std::span<const float> final_z;
    std::span<const unsigned char> transition_layers;
    std::span<const std::size_t> transition_indices;
    std::span<const float> layer_z;
    std::span<const Obstacle> obstacles;
    TransitionPhase transition_phase = TransitionPhase::none;
    ControlGenerations generations;
};

// Internal full-model backend seam. Unlike ISwarmBackend, this represents one
// complete controller tick and its reduced-order physics substeps. Host state
// may be absent for a device-resident implementation.
class ISimulationBackend {
public:
    virtual ~ISimulationBackend() = default;
    virtual void reset(const SwarmState& initial_state) = 0;
    virtual void apply_control_updates(const ControlUpdate& update) = 0;
    virtual void step(const SimulationStepInput& input) = 0;
    [[nodiscard]] virtual CompletionResult completion(
        std::span<const std::size_t> indices,
        const CompletionGate& gate,
        bool transition_active) const = 0;
    [[nodiscard]] virtual const SwarmState* host_state() const noexcept = 0;
    [[nodiscard]] virtual SwarmState* mutable_host_state() noexcept = 0;
    // Explicit synchronization boundary for command-time snapshots and tests.
    [[nodiscard]] virtual SwarmState synchronized_state() const = 0;
    [[nodiscard]] virtual TransitionPhase transition_phase() const noexcept = 0;
    [[nodiscard]] virtual std::optional<DeviceSwarmView> device_state()
        const noexcept {
        return std::nullopt;
    }
};

}  // namespace drone
