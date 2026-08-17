#pragma once

#include "core/state.hpp"

#include <cstddef>
#include <span>

namespace drone {

enum class CompletionGateKind { immediate, altitude, targets, transition };

struct CompletionGate {
    CompletionGateKind kind = CompletionGateKind::targets;
    float altitude = 0.0F;
    float position_tolerance = 2.5F;
    float altitude_tolerance = 1.0F;
    bool include_unarmed = false;
};

struct CompletionResult {
    bool reached = false;
    bool saw_active = false;
};

[[nodiscard]] CompletionResult completion_reached(
    const SwarmState& state, std::span<const std::size_t> indices,
    const CompletionGate& gate, bool transition_active) noexcept;

}  // namespace drone
