#include "sim/simulation.hpp"

#include <algorithm>

namespace drone {

void Simulation::detect_crashes() noexcept {
    auto& state = physics_.state();
    std::fill(
        crash_candidate_.begin(), crash_candidate_.end(),
        static_cast<unsigned char>(0)
    );
    const float radius_squared = config_.collision_radius * config_.collision_radius;
    if (neighbor_search_ == NeighborSearch::spatial_grid) {
        crash_grid_.build(state);
    }

    for (std::size_t i = 0; i < state.size(); ++i) {
        if (state.crashed[i] != 0U) {
            continue;
        }
        const auto check_pair = [&](std::size_t j) {
            if (j <= i) return;
            // Cascade masking is symmetric: wreck/live pairs are ignored,
            // while two drones that were live at the start of this tick both
            // enter the crash set together.
            if (state.crashed[j] != 0U) {
                return;
            }
            const float dx = state.x[i] - state.x[j];
            const float dy = state.y[i] - state.y[j];
            const float dz = state.z[i] - state.z[j];
            if (dx * dx + dy * dy + dz * dz < radius_squared) {
                crash_candidate_[i] = 1U;
                crash_candidate_[j] = 1U;
            }
        };
        if (neighbor_search_ == NeighborSearch::spatial_grid) {
            crash_grid_.for_each_candidate(state, i, check_pair);
        } else {
            for (std::size_t j = i + 1U; j < state.size(); ++j) {
                check_pair(j);
            }
        }
        const Vec3 position{state.x[i], state.y[i], state.z[i]};
        for (const auto& obstacle : obstacles_) {
            if (sample_sdf(obstacle, position).distance < 0.0F) {
                crash_candidate_[i] = 1U;
                break;
            }
        }
    }

    auto& commands = physics_.velocity_commands();
    for (std::size_t i = 0; i < state.size(); ++i) {
        if (crash_candidate_[i] != 0U && state.crashed[i] == 0U) {
            state.crashed[i] = 1U;
            state.armed[i] = 0U;
            state.motor_0[i] = 0.0F;
            state.motor_1[i] = 0.0F;
            state.motor_2[i] = 0.0F;
            state.motor_3[i] = 0.0F;
        }
        if (state.crashed[i] != 0U) {
            state.vx[i] = 0.0F;
            state.vy[i] = 0.0F;
            state.vz[i] = 0.0F;
            commands.x[i] = 0.0F;
            commands.y[i] = 0.0F;
            commands.z[i] = 0.0F;
        }
    }
}

}  // namespace drone
