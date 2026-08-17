#include "control/completion_gate.hpp"

#include <cmath>

namespace drone {

CompletionResult completion_reached(
    const SwarmState& state, std::span<const std::size_t> indices,
    const CompletionGate& gate, bool transition_active) noexcept {
    CompletionResult result;
    if (gate.kind == CompletionGateKind::immediate) {
        result.saw_active = !indices.empty();
        result.reached = result.saw_active;
        return result;
    }

    for (const std::size_t index : indices) {
        if (index >= state.size() || state.crashed[index] != 0U) continue;
        if (!gate.include_unarmed && state.armed[index] == 0U) continue;
        result.saw_active = true;
        if (gate.kind == CompletionGateKind::altitude) {
            if (std::abs(state.z[index] - gate.altitude) >
                gate.altitude_tolerance) {
                return result;
            }
            continue;
        }
        const float dx = state.target_x[index] - state.x[index];
        const float dy = state.target_y[index] - state.y[index];
        if (std::sqrt(dx * dx + dy * dy) > gate.position_tolerance ||
            std::abs(state.target_z[index] - state.z[index]) >
                gate.altitude_tolerance) {
            return result;
        }
    }
    if (gate.kind == CompletionGateKind::transition && transition_active) {
        return result;
    }
    result.reached = result.saw_active;
    return result;
}

}  // namespace drone
