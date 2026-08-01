#pragma once

#include <cstddef>

#include "core/config.hpp"
#include "core/state.hpp"
#include "sim/controller.hpp"
#include "sim/physics.hpp"

namespace drone {

class Simulation {
public:
    explicit Simulation(std::size_t count);

    void reset();
    void takeoff(float altitude);
    void set_waypoint(float x, float y, float z);
    void step();

    [[nodiscard]] const SwarmState& state() const noexcept { return physics_.state(); }
    [[nodiscard]] float time() const noexcept { return time_; }

private:
    SimulationConfig config_;
    PhysicsEngine physics_;
    ControllerCpu controller_;
    float control_dt_ = 0.02F;
    float time_ = 0.0F;
};

}  // namespace drone
