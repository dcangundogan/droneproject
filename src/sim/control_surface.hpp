#pragma once

#include "control/completion_gate.hpp"

#include <cstddef>
#include <span>

namespace drone {

enum class FormationKind { grid, circle, v, column, arrow, helix, rings };

enum class TransitionPhase {
    none,
    elevate,
    move,
    descend,
};

class ISwarmControl {
public:
    virtual ~ISwarmControl() = default;

    [[nodiscard]] virtual std::size_t drone_count() const noexcept = 0;
    virtual void takeoff(
        std::span<const std::size_t> indices, float altitude) = 0;
    virtual void land(std::span<const std::size_t> indices) = 0;
    virtual void hold_position(std::span<const std::size_t> indices) = 0;
    virtual void set_waypoint(
        std::span<const std::size_t> indices,
        float x, float y, float z) = 0;
    virtual void set_altitude(
        std::span<const std::size_t> indices, float altitude) = 0;
    virtual void set_speed_limit(
        std::span<const std::size_t> indices, float speed) = 0;
    virtual void return_home(std::span<const std::size_t> indices) = 0;
    virtual void set_formation(
        std::span<const std::size_t> indices,
        FormationKind formation, float parameter = 0.0F) = 0;

    [[nodiscard]] virtual CompletionResult completion(
        std::span<const std::size_t> indices,
        const CompletionGate& gate) = 0;
    [[nodiscard]] virtual TransitionPhase transition_phase() const noexcept = 0;
    [[nodiscard]] virtual double simulation_time() const noexcept = 0;
};

}  // namespace drone
