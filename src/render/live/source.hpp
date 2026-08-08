#pragma once

#include "core/backend.hpp"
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
};

}  // namespace drone::render
