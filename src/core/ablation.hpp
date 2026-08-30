#pragma once

#include <string_view>

#include "core/config.hpp"

namespace drone {

// Ablations of a single APF controller family, obtained by zeroing individual
// gains.
enum class ControllerAblation {
    apf_full,
    apf_no_tangent,
    apf_no_lookahead,
    apf_no_closing_rate,
    apf_naive,
};

[[nodiscard]] bool parse_controller_ablation(
    std::string_view name, ControllerAblation& out) noexcept;
[[nodiscard]] std::string_view controller_ablation_name(
    ControllerAblation ablation) noexcept;
[[nodiscard]] std::string_view controller_ablation_names() noexcept;

// Applies an ablation in place, leaving all fields outside the four documented
// knobs untouched. Ablations are idempotent and composable.
void apply_controller_ablation(
    SimulationConfig& config, ControllerAblation ablation) noexcept;

}  // namespace drone
