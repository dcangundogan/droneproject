#include "render/live/source.hpp"

#include "core/config.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <algorithm>

namespace drone::render {
namespace {
constexpr double physics_dt = 0.004;
constexpr double control_dt = 0.020;
constexpr int maximum_steps_per_frame = 32;
}

LiveSource::LiveSource(std::size_t count, BackendKind backend)
    : count_(count), backend_kind_(backend) {
    if (backend == BackendKind::cpu_parallel) {
        simulation_ = std::make_unique<Simulation>(count);
        simulation_->takeoff(default_altitude_);
        simulation_->set_waypoint(80.0F, 80.0F, default_altitude_);
    } else {
        SimulationConfig config;
        config.num_drones = count;
        backend_ = make_backend(backend, config, NeighborSearch::spatial_grid);
    }
}

LiveSource::~LiveSource() = default;

void LiveSource::advance(double wall_delta_seconds) {
    if (paused_) {
        accumulator_ = 0.0;
        return;
    }
    accumulator_ += std::clamp(wall_delta_seconds * speed_, 0.0, 0.25);
    int frame_steps = 0;
    while (accumulator_ >= physics_dt && frame_steps < maximum_steps_per_frame) {
        if (simulation_ != nullptr) {
            // The authoritative CPU Simulation owns obstacle avoidance and
            // advances five physics substeps per 20 ms control tick.
            if (accumulator_ < control_dt ||
                frame_steps + 5 > maximum_steps_per_frame) break;
            command_center_.tick(*simulation_, sim_time_);
            simulation_->step();
            accumulator_ -= control_dt;
            sim_time_ += control_dt;
            steps_ += 5;
            frame_steps += 5;
        } else {
            backend_->build_neighbors();
            backend_->compute_control(static_cast<float>(physics_dt));
            backend_->integrate(static_cast<float>(physics_dt));
            accumulator_ -= physics_dt;
            sim_time_ += physics_dt;
            ++steps_;
            ++frame_steps;
        }
    }
    if (frame_steps >= maximum_steps_per_frame - 4) {
        accumulator_ = std::min(
            accumulator_, simulation_ != nullptr ? control_dt : physics_dt);
    }
}

FrameView LiveSource::current() const noexcept {
    if (backend_kind_ == BackendKind::cuda) {
        return FrameView{sim_time_, count_, nullptr, nullptr, nullptr,
                         nullptr, nullptr, nullptr};
    }
    const SwarmState& state = simulation_ != nullptr
        ? simulation_->state() : backend_->read_state();
    return FrameView{sim_time_, state.size(), state.x.data(), state.y.data(),
                     state.z.data(), state.yaw.data(), state.armed.data(),
                     state.crashed.data()};
}

std::optional<DeviceSwarmView> LiveSource::device_state() const noexcept {
    return backend_ != nullptr ? backend_->device_state() : std::nullopt;
}

std::optional<DroneTelemetry> LiveSource::drone(std::size_t index) const noexcept {
    if (simulation_ == nullptr) return backend_->read_drone(index);
    const SwarmState& state = simulation_->state();
    if (index >= state.size()) return std::nullopt;
    return DroneTelemetry{
        state.x[index], state.y[index], state.z[index],
        state.vx[index], state.vy[index], state.vz[index], state.yaw[index],
        state.battery[index], state.health[index], state.armed[index] != 0U,
        state.crashed[index] != 0U};
}

const std::vector<Obstacle>& LiveSource::obstacles() const noexcept {
    return obstacles_;
}

void LiveSource::set_obstacles(std::vector<Obstacle> obstacles) {
    normalize_obstacles(obstacles);
    if (simulation_ != nullptr) {
        const bool initialize = obstacle_generation_ == 0 && steps_ == 0;
        simulation_->set_obstacles(std::move(obstacles));
        if (initialize) {
            simulation_->reset();
            simulation_->takeoff(default_altitude_);
            simulation_->set_waypoint(80.0F, 80.0F, default_altitude_);
        }
        obstacles_ = simulation_->obstacles();
        obstacle_generation_ = simulation_->obstacle_generation();
    } else {
        obstacles_ = std::move(obstacles);
        ++obstacle_generation_;
    }
}

void LiveSource::set_default_altitude(float altitude) {
    default_altitude_ = std::max(altitude, 0.1F);
    if (simulation_ != nullptr && steps_ != 0) {
        simulation_->takeoff(default_altitude_);
    }
}

void LiveSource::set_paused(bool paused) noexcept {
    paused_ = paused;
    accumulator_ = 0.0;
}

void LiveSource::set_speed(double speed) noexcept {
    speed_ = std::clamp(speed, 0.25, 4.0);
}

std::optional<std::uint64_t> LiveSource::issue_command(
    const CommandRequest& request,
    std::span<const std::size_t> selection) {
    if (!commands_available()) return std::nullopt;
    return command_center_.issue(request, selection, count_, sim_time_);
}

std::optional<std::vector<std::uint64_t>> LiveSource::issue_mission(
    MissionPlan& mission, CommandTarget target,
    std::span<const std::size_t> selection) {
    if (!commands_available()) return std::nullopt;
    return mission.execute(
        command_center_, target, selection, count_, sim_time_);
}

std::string_view LiveSource::backend_label() const noexcept {
    return backend_name(backend_kind_);
}

}  // namespace drone::render
