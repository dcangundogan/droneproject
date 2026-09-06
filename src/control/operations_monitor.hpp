#pragma once

#include "control/command_center.hpp"
#include "core/state.hpp"
#include "sim/spatial_grid.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace drone {

struct TelemetrySnapshot {
    double timestamp = 0.0;
    std::size_t total_count = 0;
    std::size_t active_count = 0;
    float average_altitude = 0.0F;
    float average_speed = 0.0F;
    float center_x = 0.0F;
    float center_y = 0.0F;
    float center_z = 0.0F;
    float swarm_radius = 0.0F;
    float minimum_separation = std::numeric_limits<float>::infinity();
    float average_formation_error = 0.0F;
    std::size_t separation_warning_pairs = 0;
    bool minimum_separation_exact = false;
};

enum class OperationEventKind {
    crash,
    crash_batch,
    transition_phase,
    gate_completed,
    command_failed,
    command_timeout,
    separation_warning,
};

enum class EventSubjectKind { none, drone, group, command };

struct OperationEvent {
    std::uint64_t sequence = 0;
    double timestamp = 0.0;
    OperationEventKind kind = OperationEventKind::crash;
    EventSubjectKind subject_kind = EventSubjectKind::none;
    std::uint64_t subject_id = 0;
    std::size_t count = 0;
    float value = 0.0F;
    CommandTarget command_target{};
};

class BoundedEventLog {
public:
    static constexpr std::size_t maximum_events = 256;

    void push(OperationEvent event) noexcept;
    void clear() noexcept { head_ = 0; count_ = 0; }
    [[nodiscard]] std::size_t size() const noexcept { return count_; }
    [[nodiscard]] const OperationEvent* newest(std::size_t index) const noexcept;

private:
    std::array<OperationEvent, maximum_events> events_{};
    std::size_t head_ = 0;
    std::size_t count_ = 0;
};

class OperationsMonitor {
public:
    static constexpr double update_period_seconds = 0.25;
    static constexpr float separation_warning_distance = 2.0F;
    static constexpr float initial_separation_search_distance = 2.0F;
    static constexpr float separation_search_distance = 8.0F;

    explicit OperationsMonitor(std::size_t drone_count);

    // Allocation-free after construction. `transition_phase` uses the stable
    // numeric values of TransitionPhase, with zero meaning none.
    void update(const SwarmState& state, double simulation_time,
                int transition_phase,
                const std::deque<CommandRecord>& command_history) noexcept;

    [[nodiscard]] const TelemetrySnapshot& telemetry() const noexcept {
        return telemetry_;
    }
    [[nodiscard]] const BoundedEventLog& events() const noexcept {
        return events_;
    }
    [[nodiscard]] BoundedEventLog& events() noexcept { return events_; }
    // A second, narrower lane. Both logs are 256 entries, so a swarm flying
    // in sustained proximity used to push a crash out of the only log there
    // was. Crashes, failures and timeouts land here as well as in events_,
    // and nothing that can repeat per tick ever does.
    [[nodiscard]] const BoundedEventLog& alerts() const noexcept {
        return alerts_;
    }
    // Test-only seams: the production path fills both logs through emit().
    [[nodiscard]] BoundedEventLog& events_for_test() noexcept { return events_; }
    [[nodiscard]] BoundedEventLog& alerts_for_test() noexcept { return alerts_; }

private:
    struct SeenCommand {
        std::uint64_t id = 0;
        CommandStatus status = CommandStatus::queued;
    };

    void emit(OperationEvent event) noexcept;
    [[nodiscard]] static bool is_alert(OperationEventKind kind) noexcept;
    void collect_telemetry(const SwarmState& state) noexcept;
    void collect_crashes(const SwarmState& state, double simulation_time) noexcept;
    void collect_transition(int transition_phase, double simulation_time) noexcept;
    void collect_commands(const std::deque<CommandRecord>& history) noexcept;
    void collect_separation_event(double simulation_time) noexcept;

    SpatialGridCpu grid_;
    std::vector<unsigned char> previous_crashed_;
    std::array<SeenCommand, CommandCenter::maximum_history> seen_commands_{};
    std::size_t seen_command_count_ = 0;
    TelemetrySnapshot telemetry_;
    BoundedEventLog events_;
    BoundedEventLog alerts_;
    std::uint64_t next_event_sequence_ = 1;
    int previous_transition_phase_ = 0;
    bool transition_initialized_ = false;
    bool separation_warning_active_ = false;
};

[[nodiscard]] const char* operation_event_name(OperationEventKind kind) noexcept;

}  // namespace drone
