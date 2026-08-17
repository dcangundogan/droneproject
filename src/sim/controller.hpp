#pragma once

#include <algorithm>
#include <span>
#include <vector>

#include "core/backend.hpp"
#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/physics.hpp"
#include "sim/obstacles.hpp"
#include "sim/spatial_grid.hpp"

namespace drone {

class ControllerCpu {
public:
    explicit ControllerCpu(
        const SimulationConfig& config,
        NeighborSearch neighbor_search = NeighborSearch::spatial_grid
    ) : config_(config), neighbor_search_(neighbor_search), grid_(
        config.num_drones,
        std::max(config.avoidance_radius, config.collision_radius * 2.0F)
    ) {}

    void compute(const SwarmState& state, VelocityCommands& output, float dt,
                 std::span<const float> speed_limits = {}) const;
    void set_obstacles(std::span<const Obstacle> obstacles);
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept {
        return obstacles_;
    }

private:
    SimulationConfig config_;
    NeighborSearch neighbor_search_;
    mutable SpatialGridCpu grid_;
    std::vector<Obstacle> obstacles_;
};

}  // namespace drone
