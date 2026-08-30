#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <vector>

namespace drone {
namespace {

float wrapped_angle(float y, float x) noexcept {
    float angle = std::atan2(y, x);
    if (angle < 0.0F) {
        angle += 2.0F * std::numbers::pi_v<float>;
    }
    return angle;
}

}  // namespace

void Simulation::install_transition(std::span<const Vec3> slots) {
    install_transition(slots, {});
}

void Simulation::install_transition(
    std::span<const Vec3> slots,
    std::span<const std::size_t> indices) {
    auto& state = physics_.state();
    const std::size_t count = indices.empty() ? state.size() : indices.size();
    const auto drone_index = [&](std::size_t local) {
        return indices.empty() ? local : indices[local];
    };
    std::vector<float> costs(count * count);
    for (std::size_t drone = 0; drone < count; ++drone) {
        const std::size_t global_drone = drone_index(drone);
        for (std::size_t slot = 0; slot < count; ++slot) {
            const float dx = state.x[global_drone] - slots[slot].x;
            const float dy = state.y[global_drone] - slots[slot].y;
            costs[drone * count + slot] = std::sqrt(dx * dx + dy * dy);
        }
    }

    // Dependency-free rectangular assignment. This matches the Python
    // oracle's SciPy path; the deterministic greedy policy remains useful for
    // slot construction, while the final one-to-one mapping is globally
    // minimal and avoids path crossings.
    std::vector<double> row_potential(count + 1U, 0.0);
    std::vector<double> column_potential(count + 1U, 0.0);
    std::vector<std::size_t> matched_row(count + 1U, 0U);
    std::vector<std::size_t> predecessor(count + 1U, 0U);
    for (std::size_t row = 1; row <= count; ++row) {
        matched_row[0] = row;
        std::size_t column0 = 0U;
        std::vector<double> minimum(count + 1U,
                                    std::numeric_limits<double>::infinity());
        std::vector<unsigned char> used(count + 1U, 0U);
        do {
            used[column0] = 1U;
            const std::size_t row0 = matched_row[column0];
            double delta = std::numeric_limits<double>::infinity();
            std::size_t column1 = 0U;
            for (std::size_t column = 1; column <= count; ++column) {
                if (used[column] != 0U) {
                    continue;
                }
                const double reduced =
                    static_cast<double>(costs[(row0 - 1U) * count + column - 1U]) -
                    row_potential[row0] - column_potential[column];
                if (reduced < minimum[column]) {
                    minimum[column] = reduced;
                    predecessor[column] = column0;
                }
                if (minimum[column] < delta) {
                    delta = minimum[column];
                    column1 = column;
                }
            }
            for (std::size_t column = 0; column <= count; ++column) {
                if (used[column] != 0U) {
                    row_potential[matched_row[column]] += delta;
                    column_potential[column] -= delta;
                } else {
                    minimum[column] -= delta;
                }
            }
            column0 = column1;
        } while (matched_row[column0] != 0U);
        do {
            const std::size_t column1 = predecessor[column0];
            matched_row[column0] = matched_row[column1];
            column0 = column1;
        } while (column0 != 0U);
    }
    std::vector<std::size_t> assignment(count, count);
    for (std::size_t column = 1; column <= count; ++column) {
        assignment[matched_row[column] - 1U] = column - 1U;
    }

    float mean_x = 0.0F;
    float mean_y = 0.0F;
    float mean_z = 0.0F;
    std::vector<std::size_t> travel_order(count);
    std::iota(travel_order.begin(), travel_order.end(), std::size_t{0});
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t drone = drone_index(i);
        const auto& target = slots[assignment[i]];
        final_x_[drone] = target.x;
        final_y_[drone] = target.y;
        final_z_[drone] = target.z;
        mean_x += target.x;
        mean_y += target.y;
        mean_z += target.z;
    }
    const float inverse_count = 1.0F / static_cast<float>(count);
    mean_x *= inverse_count;
    mean_y *= inverse_count;
    mean_z *= inverse_count;

    std::stable_sort(
        travel_order.begin(), travel_order.end(),
        [&costs, &assignment, count](std::size_t left, std::size_t right) {
            return costs[left * count + assignment[left]] <
                costs[right * count + assignment[right]];
        }
    );
    constexpr std::size_t layer_count = 4;
    const std::size_t chunk = count / layer_count;
    for (std::size_t layer = 0; layer < layer_count; ++layer) {
        layer_z_[layer] = mean_z + static_cast<float>(layer) * 8.0F;
        const std::size_t begin = layer * chunk;
        const std::size_t end = layer + 1U < layer_count
            ? begin + chunk
            : count;
        for (std::size_t order = begin; order < end; ++order) {
            transition_layer_[drone_index(travel_order[order])] =
                static_cast<unsigned char>(layer);
        }
    }

    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t drone = drone_index(i);
        const float layer_altitude = layer_z_[transition_layer_[drone]];
        phase2_x_[drone] = final_x_[drone];
        phase2_y_[drone] = final_y_[drone];
        phase2_z_[drone] = layer_altitude;
        state.target_x[drone] = state.x[drone];
        state.target_y[drone] = state.y[drone];
        state.target_z[drone] = layer_altitude;
        offset_x_[drone] = final_x_[drone] - mean_x;
        offset_y_[drone] = final_y_[drone] - mean_y;
        offset_z_[drone] = final_z_[drone];
    }
    formation_center_x_ = mean_x;
    formation_center_y_ = mean_y;
    formation_center_z_ = mean_z;
    transition_indices_.assign(indices.begin(), indices.end());
    transition_phase_ = TransitionPhase::elevate;
    mark_transition_changed();
    publish_control_updates();
}

void Simulation::install_helix_transition(std::span<const Vec3> slots) {
    install_helix_transition(slots, {});
}

void Simulation::install_helix_transition(
    std::span<const Vec3> slots,
    std::span<const std::size_t> indices) {
    auto& state = physics_.state();
    const std::size_t count = indices.empty() ? state.size() : indices.size();
    const auto drone_index = [&](std::size_t local) {
        return indices.empty() ? local : indices[local];
    };
    float center_x = formation_center_x_;
    float center_y = formation_center_y_;
    if (!indices.empty()) {
        center_x = 0.0F;
        center_y = 0.0F;
        for (const Vec3& slot : slots) {
            center_x += slot.x;
            center_y += slot.y;
        }
        const float inverse = 1.0F / static_cast<float>(slots.size());
        center_x *= inverse;
        center_y *= inverse;
    }
    std::vector<std::size_t> drone_order(count);
    std::vector<std::size_t> slot_order(count);
    std::iota(drone_order.begin(), drone_order.end(), std::size_t{0});
    std::iota(slot_order.begin(), slot_order.end(), std::size_t{0});
    std::stable_sort(
        drone_order.begin(), drone_order.end(),
        [&state, &drone_index, center_x, center_y](
            std::size_t left, std::size_t right) {
            return wrapped_angle(
                state.y[drone_index(left)] - center_y,
                state.x[drone_index(left)] - center_x
            ) < wrapped_angle(
                state.y[drone_index(right)] - center_y,
                state.x[drone_index(right)] - center_x
            );
        }
    );
    std::stable_sort(
        slot_order.begin(), slot_order.end(),
        [&slots, center_x, center_y](std::size_t left, std::size_t right) {
            return wrapped_angle(
                slots[left].y - center_y,
                slots[left].x - center_x
            ) < wrapped_angle(
                slots[right].y - center_y,
                slots[right].x - center_x
            );
        }
    );

    float highest = -std::numeric_limits<float>::infinity();
    for (std::size_t order = 0; order < count; ++order) {
        const std::size_t drone = drone_index(drone_order[order]);
        const auto& target = slots[slot_order[order]];
        final_x_[drone] = target.x;
        final_y_[drone] = target.y;
        final_z_[drone] = target.z;
        highest = std::max(highest, target.z);
    }
    const float elevated = highest + config_.avoidance_radius * 3.0F;
    layer_z_[0] = formation_center_z_;
    layer_z_[1] = elevated;
    layer_z_[2] = elevated;
    layer_z_[3] = elevated;
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t drone = drone_index(i);
        transition_layer_[drone] = 1U;
        phase2_x_[drone] = final_x_[drone];
        phase2_y_[drone] = final_y_[drone];
        phase2_z_[drone] = final_z_[drone];
        state.target_x[drone] = state.x[drone];
        state.target_y[drone] = state.y[drone];
        state.target_z[drone] = elevated;
        offset_x_[drone] = final_x_[drone] - center_x;
        offset_y_[drone] = final_y_[drone] - center_y;
        offset_z_[drone] = final_z_[drone];
    }
    transition_indices_.assign(indices.begin(), indices.end());
    transition_phase_ = TransitionPhase::elevate;
    mark_transition_changed();
    publish_control_updates();
}

void Simulation::advance_transition() noexcept {
    if (transition_phase_ == TransitionPhase::none) {
        return;
    }
    auto& state = physics_.state();
    const std::size_t active_count = transition_indices_.empty()
        ? state.size() : transition_indices_.size();
    const auto drone_index = [&](std::size_t local) {
        return transition_indices_.empty() ? local : transition_indices_[local];
    };
    if (transition_phase_ == TransitionPhase::elevate) {
        for (std::size_t i = 0; i < active_count; ++i) {
            const std::size_t drone = drone_index(i);
            if (transition_layer_[drone] > 0U && state.crashed[drone] == 0U &&
                std::abs(state.z[drone] -
                         layer_z_[transition_layer_[drone]]) > 2.0F) {
                return;
            }
        }
        for (std::size_t i = 0; i < active_count; ++i) {
            const std::size_t drone = drone_index(i);
            state.target_x[drone] = phase2_x_[drone];
            state.target_y[drone] = phase2_y_[drone];
            state.target_z[drone] = phase2_z_[drone];
        }
        transition_phase_ = TransitionPhase::move;
        mark_targets_changed();
        return;
    }
    if (transition_phase_ == TransitionPhase::move) {
        for (std::size_t i = 0; i < active_count; ++i) {
            const std::size_t drone = drone_index(i);
            if (state.crashed[drone] != 0U) {
                continue;
            }
            const float dx = state.x[drone] - state.target_x[drone];
            const float dy = state.y[drone] - state.target_y[drone];
            if (std::sqrt(dx * dx + dy * dy) > 2.5F) {
                return;
            }
        }
        for (std::size_t i = 0; i < active_count; ++i) {
            const std::size_t drone = drone_index(i);
            state.target_x[drone] = final_x_[drone];
            state.target_y[drone] = final_y_[drone];
            state.target_z[drone] = final_z_[drone];
        }
        transition_phase_ = TransitionPhase::descend;
        mark_targets_changed();
        return;
    }
    for (std::size_t i = 0; i < active_count; ++i) {
        const std::size_t drone = drone_index(i);
        if (transition_layer_[drone] > 0U && state.crashed[drone] == 0U &&
            std::abs(state.z[drone] - final_z_[drone]) > 1.5F) {
            return;
        }
    }
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
}

}  // namespace drone
