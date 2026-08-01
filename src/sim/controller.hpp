#pragma once

#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/physics.hpp"

namespace drone {

class ControllerCpu {
public:
    explicit ControllerCpu(const SimulationConfig& config) : config_(config) {}

    void compute(const SwarmState& state, VelocityCommands& output, float dt) const;

private:
    SimulationConfig config_;
};

}  // namespace drone
