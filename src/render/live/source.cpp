#include "render/live/source.hpp"

#include "core/config.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <filesystem>

namespace drone::render {
namespace {
constexpr double physics_dt = 0.004;
constexpr double control_dt = 0.020;
constexpr int maximum_steps_per_frame = 32;
}

LiveSource::LiveSource(std::size_t count, BackendKind backend)
    : count_(count), backend_kind_(backend), operations_(count) {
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
            if (command_playback_ != nullptr) {
                command_playback_->tick(command_center_, count_, sim_time_);
            }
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
    const auto id = command_center_.issue(request, selection, count_, sim_time_);
    if (id.has_value() && command_recorder_ != nullptr) {
        command_recorder_->record(request, selection, command_center_.groups(),
                                  count_, sim_time_);
    }
    return id;
}

std::optional<std::vector<std::uint64_t>> LiveSource::issue_mission(
    MissionPlan& mission, CommandTarget target,
    std::span<const std::size_t> selection) {
    if (!commands_available()) return std::nullopt;
    auto ids = mission.execute(
        command_center_, target, selection, count_, sim_time_);
    if (ids.has_value() && command_recorder_ != nullptr) {
        for (const std::uint64_t id : *ids) {
            const auto& history = command_center_.history();
            const auto found = std::find_if(
                history.begin(), history.end(),
                [id](const CommandRecord& record) { return record.id == id; });
            if (found != history.end()) {
                command_recorder_->record(
                    {found->type, found->target, found->parameters}, selection,
                    command_center_.groups(), count_, sim_time_);
            }
        }
    }
    return ids;
}

std::string_view LiveSource::backend_label() const noexcept {
    return backend_name(backend_kind_);
}

bool LiveSource::operations_due() const noexcept {
    return !operations_initialized_ || sim_time_ + 1.0e-9 >= next_operations_time_;
}

void LiveSource::refresh_operations() noexcept {
    if (!operations_due()) return;
    if (operations_state_ == nullptr) prepare_operations();
    if (operations_state_ == nullptr && backend_ != nullptr) {
        operations_state_ = &backend_->read_state();
        operations_readback_pending_ = false;
    }
    if (operations_state_ == nullptr) return;
    const int transition_phase = simulation_ != nullptr
        ? static_cast<int>(simulation_->transition_phase()) : 0;
    operations_.update(*operations_state_, sim_time_, transition_phase,
                       command_center_.history());
    operations_state_ = nullptr;
    operations_initialized_ = true;
    next_operations_time_ = sim_time_ + OperationsMonitor::update_period_seconds;
}

void LiveSource::prepare_operations() noexcept {
    if (!operations_due()) return;
    if (simulation_ != nullptr) {
        operations_state_ = &simulation_->state();
        return;
    }
    if (!operations_readback_pending_) {
        backend_->begin_state_readback();
        operations_readback_pending_ = true;
        return;
    }
    if (backend_->state_readback_ready()) {
        operations_state_ = &backend_->finish_state_readback();
        operations_readback_pending_ = false;
    }
}

bool LiveSource::start_command_recording(
    const std::filesystem::path& path) noexcept {
    if (!commands_available()) {
        command_io_error_ = "CPU live backend required for command recording";
        return false;
    }
    try {
        std::error_code error;
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path(), error);
            if (error) {
                command_io_error_ = "could not create command recording directory";
                return false;
            }
        }
        command_recorder_ = std::make_unique<CommandSidecarRecorder>(path);
        command_io_error_.clear();
        return true;
    } catch (const std::exception& error) {
        command_io_error_ = error.what();
        return false;
    }
}

void LiveSource::stop_command_recording() noexcept {
    if (command_recorder_ == nullptr) return;
    try {
        command_recorder_->stop();
    } catch (...) {
        command_io_error_ = "could not finish command recording";
    }
    command_recorder_.reset();
}

std::size_t LiveSource::command_recording_dropped() const noexcept {
    return command_recorder_ != nullptr ? command_recorder_->dropped() : 0U;
}

bool LiveSource::load_command_playback(
    const std::filesystem::path& path) noexcept {
    if (!commands_available()) {
        command_io_error_ = "CPU live backend required for command playback";
        return false;
    }
    try {
        command_playback_ = std::make_unique<CommandSidecarPlayback>(
            load_command_sidecar(path));
        command_io_error_.clear();
        return true;
    } catch (const std::exception& error) {
        command_io_error_ = error.what();
        return false;
    }
}

std::size_t LiveSource::command_playback_remaining() const noexcept {
    return command_playback_ != nullptr ? command_playback_->remaining() : 0U;
}

}  // namespace drone::render
