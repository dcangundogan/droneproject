#pragma once

#include "control/operations_monitor.hpp"
#include "core/state.hpp"
#include "sim/spatial_grid.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace drone {

struct MetricsRunIdentity {
    std::string run_id;
    std::uint64_t seed = 42U;
    std::string backend;
    std::string neighbor_search;
    std::size_t drone_count = 0;
    std::string scenario;
};

struct ScenarioLifecycle {
    std::size_t step_index = 0;
    std::size_t step_count = 0;
    bool finished = false;
    bool looping = false;
    float completion_tolerance = 0.0F;
    bool completion_time_available = false;
    double completion_time = 0.0;
    bool gate_satisfied = true;
    std::size_t gated_steps = 0;
};

struct MetricsRow {
    double sample_time = 0.0;
    double state_time = 0.0;
    std::size_t active_count = 0;
    std::size_t total_count = 0;
    float center_x = 0.0F;
    float center_y = 0.0F;
    float center_z = 0.0F;
    float swarm_radius = 0.0F;
    float average_altitude = 0.0F;
    float average_speed = 0.0F;
    float minimum_separation = 0.0F;
    bool minimum_separation_available = false;
    bool minimum_separation_exact = false;
    float average_formation_error = 0.0F;
    std::size_t separation_warning_pairs = 0;
    std::uint64_t cumulative_crashes = 0;
    std::uint64_t cumulative_contacts = 0;
    double total_path_length = 0.0;
    double mean_path_length = 0.0;
    std::size_t scenario_step = 0;
    std::size_t scenario_step_count = 0;
    std::size_t scenario_steps_gated = 0;
    bool scenario_finished = false;
    bool scenario_looping = false;
    bool completion_available = false;
    double completion_time = 0.0;
    bool deadlock = false;
};

class MetricsRecorder {
public:
    // p4-v1 adds scenario_steps_gated. Aggregation still accepts p2-v1, so
    // recorded P2 evidence keeps reproducing.
    static constexpr std::string_view schema_version = "p4-v1";
    static constexpr float conservative_contact_distance = 0.654F;
    static constexpr double deadlock_duration_seconds = 5.0;
    static constexpr float deadlock_speed_threshold = 0.10F;
    static constexpr float deadlock_center_threshold = 0.25F;

    MetricsRecorder(
        std::filesystem::path path, MetricsRunIdentity identity,
        std::size_t drone_count, std::size_t queue_capacity = 4096);
    ~MetricsRecorder();
    MetricsRecorder(const MetricsRecorder&) = delete;
    MetricsRecorder& operator=(const MetricsRecorder&) = delete;

    [[nodiscard]] bool start() noexcept;
    [[nodiscard]] bool sample(
        const TelemetrySnapshot& telemetry, const SwarmState& state,
        const ScenarioLifecycle& lifecycle, double sample_time,
        double state_time) noexcept;
    void stop() noexcept;

    [[nodiscard]] const MetricsRow& last_row() const noexcept { return last_row_; }
    [[nodiscard]] std::size_t dropped() const noexcept { return dropped_.load(); }
    [[nodiscard]] std::size_t rows_written() const noexcept {
        return rows_written_.load();
    }
    [[nodiscard]] std::string_view error() const noexcept;

private:
    [[nodiscard]] std::size_t pair_index(
        std::size_t first, std::size_t second) const noexcept;
    [[nodiscard]] bool bit_is_set(
        const std::vector<unsigned char>& bits, std::size_t index) const noexcept;
    void set_bit(std::vector<unsigned char>& bits, std::size_t index) noexcept;
    void derive(
        MetricsRow& row, const TelemetrySnapshot& telemetry,
        const SwarmState& state, const ScenarioLifecycle& lifecycle,
        double sample_time, double state_time) noexcept;
    void write_header();
    void write_row(const MetricsRow& row);
    void write_loop() noexcept;
    void set_error(std::string_view message) noexcept;

    std::filesystem::path path_;
    MetricsRunIdentity identity_;
    std::size_t drone_count_ = 0;
    SpatialGridCpu contact_grid_;
    StateBuffer<float> previous_x_;
    StateBuffer<float> previous_y_;
    StateBuffer<float> previous_z_;
    StateBuffer<unsigned char> previous_crashed_;
    std::vector<unsigned char> previous_contacts_;
    std::vector<unsigned char> current_contacts_;
    std::vector<MetricsRow> queue_;
    std::ofstream output_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::thread writer_;
    std::size_t head_ = 0;
    std::size_t tail_ = 0;
    std::size_t count_ = 0;
    std::atomic<std::size_t> dropped_ = 0;
    std::atomic<std::size_t> rows_written_ = 0;
    std::atomic<int> error_code_ = 0;
    std::array<char, 192> error_message_{};
    MetricsRow last_row_;
    std::uint64_t cumulative_crashes_ = 0;
    std::uint64_t cumulative_contacts_ = 0;
    double total_path_length_ = 0.0;
    double completion_time_ = 0.0;
    double deadlock_started_at_ = 0.0;
    float deadlock_center_x_ = 0.0F;
    float deadlock_center_y_ = 0.0F;
    float deadlock_center_z_ = 0.0F;
    bool positions_initialized_ = false;
    bool completion_available_ = false;
    bool deadlock_tracking_ = false;
    bool deadlock_latched_ = false;
    bool started_ = false;
    bool stopping_ = false;
};

}  // namespace drone
