#include "sim/parity_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace drone {

parity::GuardGeometry measure_guard_geometry(
    const SwarmState& state, std::span<const Obstacle> obstacles) noexcept {
    parity::GuardGeometry geometry;
    double closest_pair = std::numeric_limits<double>::infinity();
    const auto note = [](double& worst, double gap) {
        worst = std::min(worst, std::abs(gap));
    };

    for (std::size_t i = 0; i < state.size(); ++i) {
        if (state.crashed[i] != 0U) continue;
        for (std::size_t j = i + 1U; j < state.size(); ++j) {
            if (state.crashed[j] != 0U) continue;
            const double dx = static_cast<double>(state.x[i]) - state.x[j];
            const double dy = static_cast<double>(state.y[i]) - state.y[j];
            const double dz = static_cast<double>(state.z[i]) - state.z[j];
            const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            closest_pair = std::min(closest_pair, distance);
            // Per-pair predicates: any pair near the threshold is enough.
            note(geometry.closest_gap_to_crash,
                 distance - parity::crash_pair_distance_metres);
            note(geometry.closest_gap_to_warning,
                 distance - parity::separation_warning_distance_metres);
        }
        const Vec3 position{state.x[i], state.y[i], state.z[i]};
        for (const auto& obstacle : obstacles) {
            note(geometry.closest_abs_obstacle_sdf,
                 sample_sdf(obstacle, position).distance);
        }
    }

    // The exactness flag is a property of the closest pair alone, so a distant
    // pair sitting near the 8 m search limit does not make it ambiguous.
    if (closest_pair != std::numeric_limits<double>::infinity()) {
        geometry.closest_gap_to_exact_separation = std::abs(
            closest_pair - parity::separation_exact_distance_metres);
    }
    return geometry;
}

}  // namespace drone
