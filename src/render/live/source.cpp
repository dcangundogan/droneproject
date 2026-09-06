#include "render/live/source.hpp"

#include "core/config.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <filesystem>

namespace drone::render {
namespace {
constexpr double control_dt = 0.020;
constexpr int maximum_steps_per_frame = 32;
}

LiveSource::LiveSource(std::size_t count, BackendKind backend)
    : count_(count), backend_kind_(backend), operations_(count) {
    // One authoritative full-model facade for both backends. Rendering picks
    // between current() and device_state(); execution no longer forks.
    simulation_ = std::make_unique<Simulation>(
        count, backend, NeighborSearch::spatial_grid);
    issue_startup_sequence();
}

void LiveSource::issue_startup_sequence() {
    // Startup is a command sequence so it is recorded, gated and replayable
    // like any operator action: the swarm still takes off and still converges
    // on the same waypoint, but through the queue instead of a direct
    // mutation, so every swarm state change originates from a CommandRecord.
    CommandRequest takeoff{CommandType::takeoff, {CommandTargetKind::all}, {}};
    takeoff.parameters.value = default_altitude_;
    CommandRequest waypoint{CommandType::move_to, {CommandTargetKind::all}, {}};
    waypoint.parameters.x = 80.0F;
    waypoint.parameters.y = 80.0F;
    waypoint.parameters.z = default_altitude_;
    const std::array<CommandRequest, 2> startup{takeoff, waypoint};
    static_cast<void>(
        command_center_.issue_sequence(startup, {}, count_, sim_time_));
}

LiveSource::~LiveSource() = default;

void LiveSource::advance(double wall_delta_seconds) {
    if (paused_) {
        accumulator_ = 0.0;
        return;
    }
    accumulator_ += std::clamp(wall_delta_seconds * speed_, 0.0, 0.25);
    int frame_steps = 0;
    // The full model advances only in complete 20 ms control ticks, each of
    // which is exactly five physics substeps on both backends.
    while (accumulator_ >= control_dt &&
           frame_steps + 5 <= maximum_steps_per_frame) {
        if (command_playback_ != nullptr) {
            command_playback_->tick(command_center_, count_, sim_time_);
        }
        command_center_.tick(*simulation_, sim_time_);
        simulation_->step();
        accumulator_ -= control_dt;
        sim_time_ += control_dt;
        steps_ += 5;
        frame_steps += 5;
    }
    if (frame_steps >= maximum_steps_per_frame - 4) {
        accumulator_ = std::min(accumulator_, control_dt);
    }
}

FrameView LiveSource::current() const noexcept {
    if (backend_kind_ == BackendKind::cuda) {
        // Device-resident state is rendered zero-copy through device_state().
        // Returning null host pointers keeps a render frame from ever
        // initiating a device-to-host copy.
        return FrameView{sim_time_, count_, nullptr, nullptr, nullptr,
                         nullptr, nullptr, nullptr};
    }
    const SwarmState& state = simulation_->state();
    return FrameView{sim_time_, state.size(), state.x.data(), state.y.data(),
                     state.z.data(), state.yaw.data(), state.armed.data(),
                     state.crashed.data()};
}

std::optional<DeviceSwarmView> LiveSource::device_state() const noexcept {
    return simulation_->device_state();
}

const SwarmState* LiveSource::inspection_state() const noexcept {
    // Ordinary GCS inspection reads the newest completed snapshot. It never
    // issues a per-drone synchronous copy, so it reports nothing until the
    // first operational readback lands.
    return simulation_->latest_snapshot();
}

std::optional<DroneTelemetry> LiveSource::drone(std::size_t index) const noexcept {
    const SwarmState* snapshot = inspection_state();
    if (snapshot == nullptr) return std::nullopt;
    const SwarmState& state = *snapshot;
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
    const bool initialize = obstacle_generation_ == 0 && steps_ == 0;
    simulation_->set_obstacles(std::move(obstacles));
    if (initialize) {
        simulation_->reset();
        simulation_->takeoff(default_altitude_);
        simulation_->set_waypoint(80.0F, 80.0F, default_altitude_);
    }
    obstacles_ = simulation_->obstacles();
    obstacle_generation_ = simulation_->obstacle_generation();
}

void LiveSource::set_default_altitude(float altitude) {
    default_altitude_ = std::max(altitude, 0.1F);
    // Before the first tick nothing has executed yet, so the queued startup
    // sequence is simply replaced with one carrying the new altitude rather
    // than layering a correction on top of it.
    if (steps_ == 0) {
        command_center_.abort_all(*simulation_, sim_time_);
        issue_startup_sequence();
        return;
    }
    // A pack switch is a swarm state change, so it goes through the queue like
    // every other one: recorded, gated, and present in the command sidecar.
    // set_altitude is the honest verb — the swarm is already airborne.
    CommandRequest request{CommandType::set_altitude, {CommandTargetKind::all}, {}};
    request.parameters.value = default_altitude_;
    static_cast<void>(issue_command(request, {}));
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

void LiveSource::abort_all() {
    if (simulation_ == nullptr) return;
    command_center_.abort_all(*simulation_, sim_time_);
}

bool LiveSource::abort(std::uint64_t id) {
    if (simulation_ == nullptr) return false;
    return command_center_.abort(id, *simulation_, sim_time_);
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
    if (operations_state_ == nullptr) return;
    const int transition_phase =
        static_cast<int>(simulation_->transition_phase());
    operations_.update(*operations_state_, sim_time_, transition_phase,
                       command_center_.history());
    operations_state_ = nullptr;
    operations_initialized_ = true;
    next_operations_time_ = sim_time_ + OperationsMonitor::update_period_seconds;
}

void LiveSource::prepare_operations() noexcept {
    if (!operations_due()) return;
    if (backend_kind_ != BackendKind::cuda) {
        operations_state_ = &simulation_->state();
        return;
    }
    // Device state reaches the host only through the asynchronous trio, at the
    // 0.25 s operations cadence. The first call starts the copy and returns;
    // later calls publish it once the event reports it has landed. A frame
    // never waits, and an outstanding copy leaves the previous snapshot in
    // place.
    try {
        if (!operations_readback_pending_) {
            simulation_->begin_state_readback();
            operations_readback_pending_ = true;
            return;
        }
        if (simulation_->state_readback_ready()) {
            operations_state_ = &simulation_->finish_state_readback();
            operations_readback_pending_ = false;
        }
    } catch (...) {
        operations_readback_pending_ = false;
    }
}

bool LiveSource::start_command_recording(
    const std::filesystem::path& path) noexcept {
    if (!commands_available()) {
        command_io_error_ = "live simulation unavailable for command recording";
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
        command_io_error_ = "live simulation unavailable for command playback";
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
