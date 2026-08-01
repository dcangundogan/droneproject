#include "sim/simulation.hpp"

#include <cmath>

namespace drone {
namespace {

SimulationConfig make_config(std::size_t count) {
    SimulationConfig config;
    config.num_drones = count;
    config.enable_sensors = false;
    return config;
}

}  // namespace

Simulation::Simulation(std::size_t count)
    : config_(make_config(count)), physics_(config_), controller_(config_) {
    reset();
}

void Simulation::reset() {
    physics_.reset(config_.num_drones);
    auto& state = physics_.state();
    const auto columns = static_cast<std::size_t>(
        std::ceil(std::sqrt(static_cast<float>(config_.num_drones)))
    );
    const float center = static_cast<float>(columns) / 2.0F;
    for (std::size_t i = 0; i < config_.num_drones; ++i) {
        const std::size_t row = i / columns;
        const std::size_t column = i % columns;
        state.x[i] = (static_cast<float>(column) - center) * 6.0F;
        state.y[i] = (static_cast<float>(row) - center) * 6.0F;
        state.z[i] = 0.1F;
        state.target_x[i] = state.x[i];
        state.target_y[i] = state.y[i];
        state.target_z[i] = state.z[i];
    }
    time_ = 0.0F;
}

void Simulation::takeoff(float altitude) {
    physics_.arm_all();
    auto& state = physics_.state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.target_z[i] = altitude;
    }
}

void Simulation::set_waypoint(float x, float y, float z) {
    auto& state = physics_.state();
    float center_x = 0.0F;
    float center_y = 0.0F;
    for (std::size_t i = 0; i < state.size(); ++i) {
        center_x += state.x[i];
        center_y += state.y[i];
    }
    center_x /= static_cast<float>(state.size());
    center_y /= static_cast<float>(state.size());
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.target_x[i] = x + state.x[i] - center_x;
        state.target_y[i] = y + state.y[i] - center_y;
        state.target_z[i] = z;
    }
}

void Simulation::step() {
    controller_.compute(physics_.state(), physics_.velocity_commands(), control_dt_);
    constexpr std::size_t substeps = 5;
    for (std::size_t substep = 0; substep < substeps; ++substep) {
        physics_.step(config_.physics_dt);
    }
    time_ += control_dt_;
}

}  // namespace drone
