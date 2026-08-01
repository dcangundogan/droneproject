#pragma once

#include "core/config.hpp"
#include "core/state.hpp"

namespace drone {

struct VelocityCommands {
    StateBuffer<float> x;
    StateBuffer<float> y;
    StateBuffer<float> z;

    void resize(std::size_t count) {
        x.resize(count);
        y.resize(count);
        z.resize(count);
    }
};

class PhysicsEngine {
public:
    explicit PhysicsEngine(const SimulationConfig& config);

    void reset(std::size_t count);
    void arm_all() noexcept;
    void disarm_all() noexcept;
    void step(float dt);

    [[nodiscard]] SwarmState& state() noexcept { return state_; }
    [[nodiscard]] const SwarmState& state() const noexcept { return state_; }
    [[nodiscard]] VelocityCommands& velocity_commands() noexcept { return commands_; }
    [[nodiscard]] const VelocityCommands& velocity_commands() const noexcept { return commands_; }

private:
    SimulationConfig config_;
    SwarmState state_;
    VelocityCommands commands_;
};

}  // namespace drone
