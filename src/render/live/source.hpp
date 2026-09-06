#pragma once

#include "core/backend.hpp"
#include "control/command_center.hpp"
#include "control/command_recording.hpp"
#include "control/mission_plan.hpp"
#include "control/operations_monitor.hpp"
#include "render/replay/source.hpp"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

namespace drone { class Simulation; }

namespace drone::render {

class LiveSource {
public:
    LiveSource(std::size_t count, BackendKind backend);
    ~LiveSource();

    // Advances only in complete 0.020 s control ticks, each five 0.004 s
    // physics substeps, identically on CPU and CUDA. Work is capped after a
    // long pause so moving/debugging the window cannot create a spiral.
    void advance(double wall_delta_seconds);

    [[nodiscard]] FrameView current() const noexcept;
    [[nodiscard]] std::optional<DeviceSwarmView> device_state() const noexcept;
    [[nodiscard]] std::optional<DroneTelemetry> drone(std::size_t index) const noexcept;
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept;
    void set_obstacles(std::vector<Obstacle> obstacles);
    void set_default_altitude(float altitude);
    void set_paused(bool paused) noexcept;
    void set_speed(double speed) noexcept;
    [[nodiscard]] bool paused() const noexcept { return paused_; }
    [[nodiscard]] double speed() const noexcept { return speed_; }
    [[nodiscard]] bool commands_available() const noexcept {
        return simulation_ != nullptr;
    }
    [[nodiscard]] std::optional<std::uint64_t> issue_command(
        const CommandRequest& request,
        std::span<const std::size_t> selection);
    // Cancellation runs through the Simulation LiveSource already owns, so a
    // caller never needs an ISwarmControl& of its own.
    void abort_all();
    bool abort(std::uint64_t id);
    [[nodiscard]] std::optional<std::vector<std::uint64_t>> issue_mission(
        MissionPlan& mission, CommandTarget target,
        std::span<const std::size_t> selection);
    [[nodiscard]] CommandCenter& command_center() noexcept {
        return command_center_;
    }
    [[nodiscard]] const CommandCenter& command_center() const noexcept {
        return command_center_;
    }
    [[nodiscard]] std::uint64_t obstacle_generation() const noexcept {
        return obstacle_generation_;
    }
    [[nodiscard]] std::size_t count() const noexcept { return count_; }
    [[nodiscard]] double time() const noexcept { return sim_time_; }
    [[nodiscard]] BackendKind backend() const noexcept { return backend_kind_; }
    [[nodiscard]] std::string_view backend_label() const noexcept;
    [[nodiscard]] std::uint64_t steps() const noexcept { return steps_; }
    [[nodiscard]] bool operations_due() const noexcept;
    [[nodiscard]] bool operations_prepared() const noexcept {
        return operations_state_ != nullptr;
    }
    void prepare_operations() noexcept;
    void refresh_operations() noexcept;
    [[nodiscard]] const TelemetrySnapshot& telemetry() const noexcept {
        return operations_.telemetry();
    }
    [[nodiscard]] const BoundedEventLog& events() const noexcept {
        return operations_.events();
    }
    [[nodiscard]] const BoundedEventLog& alerts() const noexcept {
        return operations_.alerts();
    }
    [[nodiscard]] bool start_command_recording(
        const std::filesystem::path& path) noexcept;
    void stop_command_recording() noexcept;
    [[nodiscard]] bool command_recording() const noexcept {
        return command_recorder_ != nullptr;
    }
    [[nodiscard]] std::size_t command_recording_dropped() const noexcept;
    [[nodiscard]] bool load_command_playback(
        const std::filesystem::path& path) noexcept;
    [[nodiscard]] std::size_t command_playback_remaining() const noexcept;
    [[nodiscard]] const std::string& command_io_error() const noexcept {
        return command_io_error_;
    }

private:
    // Newest host state available for inspection: the resident state on CPU,
    // and on CUDA the most recent completed asynchronous readback. Null until
    // the first CUDA copy lands, so no render frame ever waits for one.
    [[nodiscard]] const SwarmState* inspection_state() const noexcept;
    // Queues the takeoff-and-waypoint pair that brings the swarm up.
    void issue_startup_sequence();

    std::unique_ptr<Simulation> simulation_;
    std::vector<Obstacle> obstacles_;
    std::uint64_t obstacle_generation_ = 0;
    std::size_t count_ = 0;
    BackendKind backend_kind_ = BackendKind::cpu_parallel;
    double accumulator_ = 0.0;
    double sim_time_ = 0.0;
    std::uint64_t steps_ = 0;
    float default_altitude_ = 8.0F;
    CommandCenter command_center_;
    OperationsMonitor operations_;
    std::unique_ptr<CommandSidecarRecorder> command_recorder_;
    std::unique_ptr<CommandSidecarPlayback> command_playback_;
    std::string command_io_error_;
    double next_operations_time_ = 0.0;
    bool operations_initialized_ = false;
    const SwarmState* operations_state_ = nullptr;
    bool operations_readback_pending_ = false;
    bool paused_ = false;
    double speed_ = 1.0;
};

}  // namespace drone::render
