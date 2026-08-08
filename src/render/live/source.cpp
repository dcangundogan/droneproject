#include "render/live/source.hpp"

#include "core/config.hpp"
#include "sim/simulation.hpp"

#include <algorithm>

namespace drone::render {
namespace {
constexpr double physics_dt = 0.004;
constexpr int maximum_steps_per_frame = 32;
}

LiveSource::LiveSource(std::size_t count, BackendKind backend)
    : count_(count), backend_kind_(backend) {
    SimulationConfig config;
    config.num_drones = count;
    backend_ = make_backend(backend, config, NeighborSearch::spatial_grid);

    // R4 migrates these into environment packs. Until then, reuse the one
    // existing default-obstacle path rather than cloning its declarations.
    Simulation obstacle_source(1);
    obstacle_source.use_default_obstacles();
    obstacles_ = obstacle_source.obstacles();
}

void LiveSource::advance(double wall_delta_seconds) {
    accumulator_ += std::clamp(wall_delta_seconds, 0.0, 0.25);
    int frame_steps = 0;
    while (accumulator_ >= physics_dt && frame_steps < maximum_steps_per_frame) {
        backend_->build_neighbors();
        backend_->compute_control(static_cast<float>(physics_dt));
        backend_->integrate(static_cast<float>(physics_dt));
        accumulator_ -= physics_dt;
        sim_time_ += physics_dt;
        ++steps_;
        ++frame_steps;
    }
    if (frame_steps == maximum_steps_per_frame) {
        accumulator_ = std::min(accumulator_, static_cast<double>(physics_dt));
    }
}

FrameView LiveSource::current() const noexcept {
    if (backend_kind_ == BackendKind::cuda) {
        return FrameView{sim_time_, count_, nullptr, nullptr, nullptr,
                         nullptr, nullptr, nullptr};
    }
    const SwarmState& state = backend_->read_state();
    return FrameView{sim_time_, state.size(), state.x.data(), state.y.data(),
                     state.z.data(), state.yaw.data(), state.armed.data(),
                     state.crashed.data()};
}

std::optional<DeviceSwarmView> LiveSource::device_state() const noexcept {
    return backend_->device_state();
}

std::optional<DroneTelemetry> LiveSource::drone(std::size_t index) const noexcept {
    return backend_->read_drone(index);
}

const std::vector<Obstacle>& LiveSource::obstacles() const noexcept {
    return obstacles_;
}

std::string_view LiveSource::backend_label() const noexcept {
    return backend_name(backend_kind_);
}

}  // namespace drone::render
