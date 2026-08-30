#include "core/ablation.hpp"

namespace drone {

bool parse_controller_ablation(
    std::string_view name, ControllerAblation& out) noexcept {
    if (name == "apf-full") {
        out = ControllerAblation::apf_full;
    } else if (name == "apf-no-tangent") {
        out = ControllerAblation::apf_no_tangent;
    } else if (name == "apf-no-lookahead") {
        out = ControllerAblation::apf_no_lookahead;
    } else if (name == "apf-no-closing-rate") {
        out = ControllerAblation::apf_no_closing_rate;
    } else if (name == "apf-naive") {
        out = ControllerAblation::apf_naive;
    } else {
        return false;
    }
    return true;
}

std::string_view controller_ablation_name(
    ControllerAblation ablation) noexcept {
    switch (ablation) {
    case ControllerAblation::apf_no_tangent: return "apf-no-tangent";
    case ControllerAblation::apf_no_lookahead: return "apf-no-lookahead";
    case ControllerAblation::apf_no_closing_rate: return "apf-no-closing-rate";
    case ControllerAblation::apf_naive: return "apf-naive";
    case ControllerAblation::apf_full: break;
    }
    return "apf-full";
}

std::string_view controller_ablation_names() noexcept {
    return "apf-full, apf-no-tangent, apf-no-lookahead, "
           "apf-no-closing-rate, apf-naive";
}

void apply_controller_ablation(
    SimulationConfig& config, ControllerAblation ablation) noexcept {
    const bool naive = ablation == ControllerAblation::apf_naive;
    if (naive || ablation == ControllerAblation::apf_no_tangent) {
        config.obstacle_tangent_gain = 0.0F;
    }
    if (naive || ablation == ControllerAblation::apf_no_lookahead) {
        config.obstacle_lookahead_time = 0.0F;
    }
    if (naive || ablation == ControllerAblation::apf_no_closing_rate) {
        config.drone_approach_boost = 0.0F;
        config.obstacle_approach_boost = 0.0F;
    }
}

}  // namespace drone
