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
    auto& state = physics_.state();
    const std::size_t count = state.size();
    std::vector<float> costs(count * count);
    for (std::size_t drone = 0; drone < count; ++drone) {
        for (std::size_t slot = 0; slot < count; ++slot) {
            const float dx = state.x[drone] - slots[slot].x;
            const float dy = state.y[drone] - slots[slot].y;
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
        const auto& target = slots[assignment[i]];
        final_x_[i] = target.x;
        final_y_[i] = target.y;
        final_z_[i] = target.z;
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
            transition_layer_[travel_order[order]] =
                static_cast<unsigned char>(layer);
        }
    }

    for (std::size_t i = 0; i < count; ++i) {
        const float layer_altitude = layer_z_[transition_layer_[i]];
        phase2_x_[i] = final_x_[i];
        phase2_y_[i] = final_y_[i];
        phase2_z_[i] = layer_altitude;
        state.target_x[i] = state.x[i];
        state.target_y[i] = state.y[i];
        state.target_z[i] = layer_altitude;
        offset_x_[i] = final_x_[i] - mean_x;
        offset_y_[i] = final_y_[i] - mean_y;
        offset_z_[i] = final_z_[i];
    }
    formation_center_x_ = mean_x;
    formation_center_y_ = mean_y;
    formation_center_z_ = mean_z;
    transition_phase_ = TransitionPhase::elevate;
}

void Simulation::install_helix_transition(std::span<const Vec3> slots) {
    auto& state = physics_.state();
    const std::size_t count = state.size();
    std::vector<std::size_t> drone_order(count);
    std::vector<std::size_t> slot_order(count);
    std::iota(drone_order.begin(), drone_order.end(), std::size_t{0});
    std::iota(slot_order.begin(), slot_order.end(), std::size_t{0});
    std::stable_sort(
        drone_order.begin(), drone_order.end(),
        [&state, this](std::size_t left, std::size_t right) {
            return wrapped_angle(
                state.y[left] - formation_center_y_,
                state.x[left] - formation_center_x_
            ) < wrapped_angle(
                state.y[right] - formation_center_y_,
                state.x[right] - formation_center_x_
            );
        }
    );
    std::stable_sort(
        slot_order.begin(), slot_order.end(),
        [&slots, this](std::size_t left, std::size_t right) {
            return wrapped_angle(
                slots[left].y - formation_center_y_,
                slots[left].x - formation_center_x_
            ) < wrapped_angle(
                slots[right].y - formation_center_y_,
                slots[right].x - formation_center_x_
            );
        }
    );

    float highest = -std::numeric_limits<float>::infinity();
    for (std::size_t order = 0; order < count; ++order) {
        const std::size_t drone = drone_order[order];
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
        transition_layer_[i] = 1U;
        phase2_x_[i] = final_x_[i];
        phase2_y_[i] = final_y_[i];
        phase2_z_[i] = final_z_[i];
        state.target_x[i] = state.x[i];
        state.target_y[i] = state.y[i];
        state.target_z[i] = elevated;
        offset_x_[i] = final_x_[i] - formation_center_x_;
        offset_y_[i] = final_y_[i] - formation_center_y_;
        offset_z_[i] = final_z_[i];
    }
    transition_phase_ = TransitionPhase::elevate;
}

void Simulation::advance_transition() noexcept {
    if (transition_phase_ == TransitionPhase::none) {
        return;
    }
    auto& state = physics_.state();
    if (transition_phase_ == TransitionPhase::elevate) {
        for (std::size_t i = 0; i < state.size(); ++i) {
            if (transition_layer_[i] > 0U && state.crashed[i] == 0U &&
                std::abs(state.z[i] - layer_z_[transition_layer_[i]]) > 2.0F) {
                return;
            }
        }
        for (std::size_t i = 0; i < state.size(); ++i) {
            state.target_x[i] = phase2_x_[i];
            state.target_y[i] = phase2_y_[i];
            state.target_z[i] = phase2_z_[i];
        }
        transition_phase_ = TransitionPhase::move;
        return;
    }
    if (transition_phase_ == TransitionPhase::move) {
        for (std::size_t i = 0; i < state.size(); ++i) {
            if (state.crashed[i] != 0U) {
                continue;
            }
            const float dx = state.x[i] - state.target_x[i];
            const float dy = state.y[i] - state.target_y[i];
            if (std::sqrt(dx * dx + dy * dy) > 2.5F) {
                return;
            }
        }
        for (std::size_t i = 0; i < state.size(); ++i) {
            state.target_x[i] = final_x_[i];
            state.target_y[i] = final_y_[i];
            state.target_z[i] = final_z_[i];
        }
        transition_phase_ = TransitionPhase::descend;
        return;
    }
    for (std::size_t i = 0; i < state.size(); ++i) {
        if (transition_layer_[i] > 0U && state.crashed[i] == 0U &&
            std::abs(state.z[i] - final_z_[i]) > 1.5F) {
            return;
        }
    }
    transition_phase_ = TransitionPhase::none;
}

}  // namespace drone
