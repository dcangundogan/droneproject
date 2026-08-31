#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace drone {

void Simulation::formation_grid(float spacing) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    const float grid_center_x = formation_center_x_;
    const float grid_center_y = formation_center_y_;
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        const float extra = std::max(
            0.0F, static_cast<float>(config_.num_drones) - 25.0F
        ) * 0.06F;
        spacing = std::round(
            (config_.avoidance_radius * 1.5F + extra) * 120.0F
        ) / 100.0F;
    }
    const auto columns = static_cast<std::size_t>(std::ceil(
        std::sqrt(static_cast<float>(config_.num_drones))
    ));
    std::vector<Vec3> slots(config_.num_drones);
    for (std::size_t i = 0; i < slots.size(); ++i) {
        const std::size_t row = i / columns;
        const std::size_t column = i % columns;
        slots[i] = {
            formation_center_x_ +
                (static_cast<float>(column) - static_cast<float>(columns) / 2.0F) * spacing,
            formation_center_y_ +
                (static_cast<float>(row) - static_cast<float>(columns) / 2.0F) * spacing,
            altitude,
        };
    }
    install_transition(slots);
    // Grid is the one source formation whose transition retains the prior
    // formation centre instead of replacing it with the (asymmetric) finite
    // grid's arithmetic mean. Subsequent formation commands depend on this.
    formation_center_x_ = grid_center_x;
    formation_center_y_ = grid_center_y;
    formation_center_z_ = altitude;
    for (std::size_t i = 0; i < slots.size(); ++i) {
        offset_x_[i] = final_x_[i] - grid_center_x;
        offset_y_[i] = final_y_[i] - grid_center_y;
        offset_z_[i] = 0.0F;
    }
}

void Simulation::formation_circle(float radius) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    radius = std::max({
        radius,
        static_cast<float>(config_.num_drones) * 6.0F /
            (2.0F * std::numbers::pi_v<float>),
        10.0F,
    });
    const std::size_t count = config_.num_drones;
    std::vector<double> target_angles(count);
    for (std::size_t i = 0; i < count; ++i) {
        target_angles[i] = 2.0 * std::numbers::pi *
            static_cast<double>(i) / static_cast<double>(count);
    }
    const auto& state = physics_.state();
    std::vector<std::size_t> drone_order(count);
    for (std::size_t i = 0; i < count; ++i) {
        drone_order[i] = i;
    }
    const auto angle_for_drone = [this, &state](std::size_t i) {
        double angle = std::atan2(
            static_cast<double>(state.y[i] - formation_center_y_),
            static_cast<double>(state.x[i] - formation_center_x_)
        );
        if (angle < 0.0) {
            angle += 2.0 * std::numbers::pi;
        }
        return angle;
    };
    std::sort(
        drone_order.begin(), drone_order.end(),
        [&angle_for_drone](std::size_t left, std::size_t right) {
            return angle_for_drone(left) < angle_for_drone(right);
        }
    );
    const double first_angle = angle_for_drone(drone_order.front());
    std::size_t start = 0;
    for (std::size_t i = 1; i < count; ++i) {
        if (std::abs(target_angles[i] - first_angle) <
            std::abs(target_angles[start] - first_angle)) {
            start = i;
        }
    }
    std::vector<Vec3> slots(count);
    for (std::size_t order = 0; order < count; ++order) {
        const double angle = target_angles[(order + start) % count];
        slots[drone_order[order]] = {
            formation_center_x_ + radius * static_cast<float>(std::cos(angle)),
            formation_center_y_ + radius * static_cast<float>(std::sin(angle)),
            altitude,
        };
    }
    install_transition(slots);
}

void Simulation::formation_v(float spacing) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        spacing = std::max(6.0F, config_.avoidance_radius * 1.4F);
    }
    constexpr float angle = 40.0F * std::numbers::pi_v<float> / 180.0F;
    std::vector<Vec3> slots(config_.num_drones);
    for (std::size_t i = 0; i < slots.size(); ++i) {
        const float arm = i == 0 ? 0.0F : static_cast<float>((i + 1U) / 2U);
        const float side = i == 0 ? 0.0F : (i % 2U == 1U ? 1.0F : -1.0F);
        slots[i] = {
            formation_center_x_ + side * arm * spacing * std::cos(angle),
            formation_center_y_ - arm * spacing * std::sin(angle),
            altitude,
        };
    }
    install_transition(slots);
}

void Simulation::formation_column(float spacing) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        spacing = std::max(6.0F, config_.avoidance_radius * 1.4F);
    }
    std::vector<Vec3> slots(config_.num_drones);
    for (std::size_t i = 0; i < slots.size(); ++i) {
        slots[i] = {
            formation_center_x_,
            formation_center_y_ +
                (static_cast<float>(i) -
                 (static_cast<float>(slots.size()) - 1.0F) / 2.0F) * spacing,
            altitude,
        };
    }
    install_transition(slots);
}

void Simulation::formation_arrow(float spacing) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        spacing = std::max(7.0F, config_.avoidance_radius * 1.5F);
    }
    std::vector<Vec3> slots;
    slots.reserve(config_.num_drones);
    for (std::size_t row = 0; slots.size() < config_.num_drones; ++row) {
        for (std::size_t column = 0;
             column <= row && slots.size() < config_.num_drones; ++column) {
            slots.push_back({
                formation_center_x_ +
                    (static_cast<float>(column) - static_cast<float>(row) / 2.0F) * spacing,
                formation_center_y_ - static_cast<float>(row) * spacing,
                altitude,
            });
        }
    }
    install_transition(slots);
}

void Simulation::formation_helix() {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    const float count = static_cast<float>(config_.num_drones);
    const float turns = std::max(1.5F, std::min(count / 25.0F, 3.0F));
    const float minimum_arc = config_.avoidance_radius * 2.5F;
    const float radius = std::max(
        15.0F,
        minimum_arc * count / (turns * 2.0F * std::numbers::pi_v<float>)
    );
    const float height_span = std::max(
        20.0F, turns * config_.avoidance_radius * 3.0F
    );
    std::vector<Vec3> slots(config_.num_drones);
    for (std::size_t i = 0; i < slots.size(); ++i) {
        const float t = static_cast<float>(i) / count;
        const float angle = t * turns * 2.0F * std::numbers::pi_v<float>;
        slots[i] = {
            formation_center_x_ + radius * std::cos(angle),
            formation_center_y_ + radius * std::sin(angle),
            altitude + (t - 0.5F) * height_span,
        };
    }
    install_helix_transition(slots);
}

void Simulation::formation_rings(float spacing) {
    (void)synchronized_control_state();
    const float altitude = std::max(cruise_altitude_, 3.0F);
    if (spacing <= 0.0F && formation_spacing_override_ > 0.0F) {
        spacing = formation_spacing_override_;
    }
    if (spacing <= 0.0F) {
        spacing = std::max(6.0F, config_.avoidance_radius * 1.3F);
    }
    const std::size_t inner = std::min(
        config_.num_drones, std::max<std::size_t>(3, config_.num_drones / 3U)
    );
    const std::size_t outer = config_.num_drones - inner;
    const float inner_radius = std::max(
        spacing * static_cast<float>(inner) /
            (2.0F * std::numbers::pi_v<float>),
        spacing * 2.0F
    );
    const float outer_radius = inner_radius + std::max(
        outer == 0U ? 0.0F :
            spacing * static_cast<float>(outer) /
                (2.0F * std::numbers::pi_v<float>),
        spacing * 3.0F
    );
    std::vector<Vec3> slots(config_.num_drones);
    for (std::size_t i = 0; i < slots.size(); ++i) {
        const bool is_inner = i < inner;
        const std::size_t ring_index = is_inner ? i : i - inner;
        const std::size_t ring_count = is_inner ? inner : outer;
        const float angle = 2.0F * std::numbers::pi_v<float> *
            static_cast<float>(ring_index) / static_cast<float>(ring_count);
        const float radius = is_inner ? inner_radius : outer_radius;
        slots[i] = {
            formation_center_x_ + radius * std::cos(angle),
            formation_center_y_ + radius * std::sin(angle),
            altitude,
        };
    }
    install_transition(slots);
}

}  // namespace drone
