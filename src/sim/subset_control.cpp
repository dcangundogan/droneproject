#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace drone {
namespace {

std::vector<std::size_t> valid_indices(
    std::span<const std::size_t> indices, std::size_t count) {
    std::vector<std::size_t> result;
    result.reserve(indices.size());
    for (const std::size_t index : indices) {
        if (index < count) result.push_back(index);
    }
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

}  // namespace

void Simulation::takeoff(
    std::span<const std::size_t> indices, float altitude) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    for (const std::size_t index : indices) {
        if (index >= state.size()) continue;
        state.armed[index] = state.crashed[index] == 0U ? 1U : 0U;
        state.target_z[index] = altitude;
        cruise_altitudes_[index] = altitude;
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::land(std::span<const std::size_t> indices) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    for (const std::size_t index : indices) {
        if (index >= state.size()) continue;
        if (state.crashed[index] == 0U) state.target_z[index] = 0.1F;
        cruise_altitudes_[index] = 0.1F;
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::hold_position(std::span<const std::size_t> indices) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    for (const std::size_t index : indices) {
        if (index >= state.size()) continue;
        state.target_x[index] = state.x[index];
        state.target_y[index] = state.y[index];
        state.target_z[index] = state.z[index];
        cruise_altitudes_[index] = state.z[index];
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::set_waypoint(
    std::span<const std::size_t> indices, float x, float y, float z) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    const auto valid = valid_indices(indices, state.size());
    if (valid.empty()) return;
    float center_x = 0.0F;
    float center_y = 0.0F;
    for (const std::size_t index : valid) {
        center_x += state.x[index];
        center_y += state.y[index];
    }
    const float inverse = 1.0F / static_cast<float>(valid.size());
    center_x *= inverse;
    center_y *= inverse;
    for (const std::size_t index : valid) {
        offset_x_[index] = state.x[index] - center_x;
        offset_y_[index] = state.y[index] - center_y;
        offset_z_[index] = 0.0F;
        state.target_x[index] = x + offset_x_[index];
        state.target_y[index] = y + offset_y_[index];
        state.target_z[index] = z;
        cruise_altitudes_[index] = z;
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::set_altitude(
    std::span<const std::size_t> indices, float altitude) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    for (const std::size_t index : indices) {
        if (index >= state.size()) continue;
        state.target_z[index] = altitude;
        cruise_altitudes_[index] = altitude;
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::set_speed_limit(
    std::span<const std::size_t> indices, float speed) {
    const float bounded = std::clamp(speed, 0.1F, config_.max_velocity_xy);
    for (const std::size_t index : indices) {
        if (index < speed_limit_.size()) speed_limit_[index] = bounded;
    }
    mark_speed_changed();
    publish_control_updates();
}

void Simulation::return_home(std::span<const std::size_t> indices) {
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    auto& state = synchronized_control_state();
    for (const std::size_t index : indices) {
        if (index >= state.size()) continue;
        state.target_x[index] = home_x_[index];
        state.target_y[index] = home_y_[index];
        state.target_z[index] = std::max(cruise_altitudes_[index], 3.0F);
    }
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::set_formation(
    std::span<const std::size_t> indices, FormationKind formation,
    float parameter) {
    const auto& synchronized = synchronized_control_state();
    const auto valid = valid_indices(indices, synchronized.size());
    if (valid.empty()) return;
    const auto& state = synchronized;
    float center_x = 0.0F;
    float center_y = 0.0F;
    float altitude = 0.0F;
    for (const std::size_t index : valid) {
        center_x += state.target_x[index];
        center_y += state.target_y[index];
        altitude += cruise_altitudes_[index];
    }
    const float inverse = 1.0F / static_cast<float>(valid.size());
    center_x *= inverse;
    center_y *= inverse;
    altitude = std::max(altitude * inverse, 3.0F);

    const std::size_t count = valid.size();
    std::vector<Vec3> slots;
    slots.reserve(count);
    if (formation == FormationKind::grid) {
        float spacing = parameter;
        if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
            spacing = formation_spacing_override_;
        }
        if (spacing <= 0.0F) {
            const float extra = std::max(
                0.0F, static_cast<float>(count) - 25.0F) * 0.06F;
            spacing = std::round(
                (config_.avoidance_radius * 1.5F + extra) * 120.0F) / 100.0F;
        }
        const auto columns = static_cast<std::size_t>(
            std::ceil(std::sqrt(static_cast<float>(count))));
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t row = i / columns;
            const std::size_t column = i % columns;
            slots.push_back({
                center_x + (static_cast<float>(column) -
                            static_cast<float>(columns) / 2.0F) * spacing,
                center_y + (static_cast<float>(row) -
                            static_cast<float>(columns) / 2.0F) * spacing,
                altitude});
        }
    } else if (formation == FormationKind::circle) {
        const float radius = std::max({
            parameter,
            static_cast<float>(count) * 6.0F /
                (2.0F * std::numbers::pi_v<float>),
            10.0F});
        for (std::size_t i = 0; i < count; ++i) {
            const float angle = 2.0F * std::numbers::pi_v<float> *
                static_cast<float>(i) / static_cast<float>(count);
            slots.push_back({center_x + radius * std::cos(angle),
                             center_y + radius * std::sin(angle), altitude});
        }
    } else if (formation == FormationKind::v) {
        const float spacing = parameter > 0.0F ? parameter :
            formation_spacing_override_ > 0.0F ? formation_spacing_override_ :
            std::max(6.0F, config_.avoidance_radius * 1.4F);
        constexpr float angle = 40.0F * std::numbers::pi_v<float> / 180.0F;
        for (std::size_t i = 0; i < count; ++i) {
            const float arm = i == 0 ? 0.0F : static_cast<float>((i + 1U) / 2U);
            const float side = i == 0 ? 0.0F : (i % 2U == 1U ? 1.0F : -1.0F);
            slots.push_back({center_x + side * arm * spacing * std::cos(angle),
                             center_y - arm * spacing * std::sin(angle), altitude});
        }
    } else if (formation == FormationKind::column) {
        const float spacing = parameter > 0.0F ? parameter :
            formation_spacing_override_ > 0.0F ? formation_spacing_override_ :
            std::max(6.0F, config_.avoidance_radius * 1.4F);
        for (std::size_t i = 0; i < count; ++i) {
            slots.push_back({
                center_x,
                center_y + (static_cast<float>(i) -
                            (static_cast<float>(count) - 1.0F) / 2.0F) * spacing,
                altitude});
        }
    } else if (formation == FormationKind::arrow) {
        const float spacing = parameter > 0.0F ? parameter :
            formation_spacing_override_ > 0.0F ? formation_spacing_override_ :
            std::max(7.0F, config_.avoidance_radius * 1.5F);
        for (std::size_t row = 0; slots.size() < count; ++row) {
            for (std::size_t column = 0;
                 column <= row && slots.size() < count; ++column) {
                slots.push_back({
                    center_x + (static_cast<float>(column) -
                                static_cast<float>(row) / 2.0F) * spacing,
                    center_y - static_cast<float>(row) * spacing, altitude});
            }
        }
    } else if (formation == FormationKind::helix) {
        const float count_float = static_cast<float>(count);
        const float turns = std::max(1.5F, std::min(count_float / 25.0F, 3.0F));
        const float minimum_arc = config_.avoidance_radius * 2.5F;
        const float radius = std::max(
            15.0F, minimum_arc * count_float /
                (turns * 2.0F * std::numbers::pi_v<float>));
        const float height_span = std::max(
            20.0F, turns * config_.avoidance_radius * 3.0F);
        for (std::size_t i = 0; i < count; ++i) {
            const float t = static_cast<float>(i) / count_float;
            const float angle = t * turns * 2.0F * std::numbers::pi_v<float>;
            slots.push_back({center_x + radius * std::cos(angle),
                             center_y + radius * std::sin(angle),
                             altitude + (t - 0.5F) * height_span});
        }
    } else {
        const float spacing = parameter > 0.0F ? parameter :
            formation_spacing_override_ > 0.0F ? formation_spacing_override_ :
            std::max(6.0F, config_.avoidance_radius * 1.3F);
        const std::size_t inner = std::min(
            count, std::max<std::size_t>(3, count / 3U));
        const std::size_t outer = count - inner;
        const float inner_radius = std::max(
            spacing * static_cast<float>(inner) /
                (2.0F * std::numbers::pi_v<float>), spacing * 2.0F);
        const float outer_radius = inner_radius + std::max(
            outer == 0U ? 0.0F : spacing * static_cast<float>(outer) /
                (2.0F * std::numbers::pi_v<float>), spacing * 3.0F);
        for (std::size_t i = 0; i < count; ++i) {
            const bool is_inner = i < inner;
            const std::size_t ring_index = is_inner ? i : i - inner;
            const std::size_t ring_count = is_inner ? inner : outer;
            const float angle = 2.0F * std::numbers::pi_v<float> *
                static_cast<float>(ring_index) /
                static_cast<float>(ring_count);
            const float radius = is_inner ? inner_radius : outer_radius;
            slots.push_back({center_x + radius * std::cos(angle),
                             center_y + radius * std::sin(angle), altitude});
        }
    }

    if (formation == FormationKind::helix) {
        install_helix_transition(slots, valid);
    } else {
        install_transition(slots, valid);
    }
}

}  // namespace drone
