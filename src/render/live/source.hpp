#pragma once

#include "core/backend.hpp"
#include "control/command_center.hpp"
#include "control/mission_plan.hpp"
#include "render/replay/source.hpp"

#include <cstddef>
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

    // Advances at the engine's fixed 0.004 s physics cadence. Work is capped
    // after a long pause so moving/debugging the window cannot create a spiral.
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

private:
    std::unique_ptr<ISwarmBackend> backend_;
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
    bool paused_ = false;
    double speed_ = 1.0;
};

}  // namespace drone::render
