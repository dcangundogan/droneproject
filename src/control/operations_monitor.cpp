#include "control/operations_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace drone {

void BoundedEventLog::push(OperationEvent event) noexcept {
    events_[head_] = event;
    head_ = (head_ + 1U) % maximum_events;
    count_ = std::min(count_ + 1U, maximum_events);
}

const OperationEvent* BoundedEventLog::newest(std::size_t index) const noexcept {
    if (index >= count_) return nullptr;
    const std::size_t slot =
        (head_ + maximum_events - 1U - index) % maximum_events;
    return &events_[slot];
}

OperationsMonitor::OperationsMonitor(std::size_t drone_count)
    : grid_(drone_count, initial_separation_search_distance),
      previous_crashed_(drone_count, 0U) {
}

bool OperationsMonitor::is_alert(OperationEventKind kind) noexcept {
    return kind == OperationEventKind::crash ||
           kind == OperationEventKind::crash_batch ||
           kind == OperationEventKind::command_failed ||
           kind == OperationEventKind::command_timeout;
}

void OperationsMonitor::emit(OperationEvent event) noexcept {
    event.sequence = next_event_sequence_++;
    events_.push(event);
    // The alert lane is a copy, not a move: the main stream stays a complete
    // chronological record and the operator keeps a lane that routine traffic
    // cannot flood.
    if (is_alert(event.kind)) alerts_.push(event);
}

void OperationsMonitor::collect_telemetry(const SwarmState& state) noexcept {
    TelemetrySnapshot next;
    next.timestamp = telemetry_.timestamp;
    next.total_count = state.size();
    if (state.size() == 0U) {
        telemetry_ = next;
        return;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    double sum_speed = 0.0;
    double sum_error = 0.0;
    for (std::size_t index = 0; index < state.size(); ++index) {
        if (state.crashed[index] != 0U || state.armed[index] == 0U) continue;
        ++next.active_count;
        sum_x += state.x[index];
        sum_y += state.y[index];
        sum_z += state.z[index];
        const double vx = state.vx[index];
        const double vy = state.vy[index];
        const double vz = state.vz[index];
        sum_speed += std::sqrt(vx * vx + vy * vy + vz * vz);
        const double dx = static_cast<double>(state.target_x[index]) - state.x[index];
        const double dy = static_cast<double>(state.target_y[index]) - state.y[index];
        const double dz = static_cast<double>(state.target_z[index]) - state.z[index];
        sum_error += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    if (next.active_count == 0U) {
        telemetry_ = next;
        return;
    }
    const double inverse = 1.0 / static_cast<double>(next.active_count);
    next.center_x = static_cast<float>(sum_x * inverse);
    next.center_y = static_cast<float>(sum_y * inverse);
    next.center_z = static_cast<float>(sum_z * inverse);
    next.average_altitude = next.center_z;
    next.average_speed = static_cast<float>(sum_speed * inverse);
    next.average_formation_error = static_cast<float>(sum_error * inverse);

    float radius_squared = 0.0F;
    float minimum_squared = std::numeric_limits<float>::infinity();
    const float warning_squared =
        separation_warning_distance * separation_warning_distance;
    for (std::size_t index = 0; index < state.size(); ++index) {
        if (state.crashed[index] != 0U || state.armed[index] == 0U) continue;
        const float center_dx = state.x[index] - next.center_x;
        const float center_dy = state.y[index] - next.center_y;
        const float center_dz = state.z[index] - next.center_z;
        radius_squared = std::max(
            radius_squared,
            center_dx * center_dx + center_dy * center_dy + center_dz * center_dz);
    }
    const auto collect_pairs = [&]() noexcept {
        grid_.build_serial(state);
        grid_.for_each_unique_pair(
            state, [&](std::size_t index, std::size_t candidate) noexcept {
            if (state.crashed[index] != 0U || state.armed[index] == 0U ||
                state.crashed[candidate] != 0U || state.armed[candidate] == 0U) {
                return;
            }
            const float dx = state.x[index] - state.x[candidate];
            const float dy = state.y[index] - state.y[candidate];
            const float dz = state.z[index] - state.z[candidate];
            const float distance_squared = dx * dx + dy * dy + dz * dz;
            minimum_squared = std::min(minimum_squared, distance_squared);
            if (distance_squared < warning_squared) {
                ++next.separation_warning_pairs;
            }
        });
    };
    grid_.set_cell_size(initial_separation_search_distance);
    collect_pairs();
    if (!std::isfinite(minimum_squared) ||
        minimum_squared > initial_separation_search_distance *
                              initial_separation_search_distance) {
        minimum_squared = std::numeric_limits<float>::infinity();
        next.separation_warning_pairs = 0U;
        grid_.set_cell_size(separation_search_distance);
        collect_pairs();
    }
    next.swarm_radius = std::sqrt(radius_squared);
    if (std::isfinite(minimum_squared)) {
        next.minimum_separation = std::sqrt(minimum_squared);
        next.minimum_separation_exact =
            next.minimum_separation <= separation_search_distance;
    }
    telemetry_ = next;
}

void OperationsMonitor::collect_crashes(
    const SwarmState& state, double simulation_time) noexcept {
    constexpr std::size_t individual_limit = 8;
    std::array<std::size_t, individual_limit> new_crashes{};
    std::size_t crash_count = 0;
    const std::size_t count = std::min(state.size(), previous_crashed_.size());
    for (std::size_t index = 0; index < count; ++index) {
        if (state.crashed[index] != 0U && previous_crashed_[index] == 0U) {
            if (crash_count < individual_limit) new_crashes[crash_count] = index;
            ++crash_count;
        }
        previous_crashed_[index] = state.crashed[index];
    }
    if (crash_count > individual_limit) {
        emit({0, simulation_time, OperationEventKind::crash_batch,
              EventSubjectKind::none, 0, crash_count});
        return;
    }
    for (std::size_t index = 0; index < crash_count; ++index) {
        emit({0, simulation_time, OperationEventKind::crash,
              EventSubjectKind::drone, new_crashes[index], 1});
    }
}

void OperationsMonitor::collect_transition(
    int transition_phase, double simulation_time) noexcept {
    if (!transition_initialized_) {
        previous_transition_phase_ = transition_phase;
        transition_initialized_ = true;
        return;
    }
    if (transition_phase == previous_transition_phase_) return;
    emit({0, simulation_time, OperationEventKind::transition_phase,
          EventSubjectKind::none,
          static_cast<std::uint64_t>(std::max(transition_phase, 0)), 1});
    previous_transition_phase_ = transition_phase;
}

void OperationsMonitor::collect_commands(
    const std::deque<CommandRecord>& history) noexcept {
    std::array<SeenCommand, CommandCenter::maximum_history> next_seen{};
    std::size_t next_count = 0;
    for (const CommandRecord& record : history) {
        CommandStatus previous = CommandStatus::queued;
        bool found = false;
        for (std::size_t index = 0; index < seen_command_count_; ++index) {
            if (seen_commands_[index].id == record.id) {
                previous = seen_commands_[index].status;
                found = true;
                break;
            }
        }
        if (next_count < next_seen.size()) {
            next_seen[next_count++] = {record.id, record.status};
        }
        const bool terminal = record.status == CommandStatus::completed ||
                              record.status == CommandStatus::failed;
        if (terminal && (!found || previous != record.status)) {
            OperationEventKind kind = OperationEventKind::gate_completed;
            if (record.status == CommandStatus::failed) {
                kind = record.failure == "completion gate timed out"
                    ? OperationEventKind::command_timeout
                    : OperationEventKind::command_failed;
            }
            EventSubjectKind subject = EventSubjectKind::command;
            std::uint64_t subject_id = record.id;
            if (record.target.kind == CommandTargetKind::single) {
                subject = EventSubjectKind::drone;
                subject_id = record.target.drone_index;
            } else if (record.target.kind == CommandTargetKind::group) {
                subject = EventSubjectKind::group;
                subject_id = record.target.group_id;
            }
            emit({0, record.finished_at, kind, subject, subject_id,
                  record.affected_count, 0.0F, record.target});
        }
    }
    seen_commands_ = next_seen;
    seen_command_count_ = next_count;
}

void OperationsMonitor::collect_separation_event(double simulation_time) noexcept {
    // Only the transition into a warning state is an event. Emitting every
    // 2 s for as long as a pair stayed close turned a single sustained
    // condition into an unbounded stream; the live pair count is telemetry,
    // and the EVENTS section reads it straight from the snapshot.
    const bool warning_now = telemetry_.separation_warning_pairs != 0U;
    if (warning_now && !separation_warning_active_) {
        emit({0, simulation_time, OperationEventKind::separation_warning,
              EventSubjectKind::none, 0, telemetry_.separation_warning_pairs,
              telemetry_.minimum_separation});
    }
    separation_warning_active_ = warning_now;
}

void OperationsMonitor::update(
    const SwarmState& state, double simulation_time, int transition_phase,
    const std::deque<CommandRecord>& command_history) noexcept {
    telemetry_.timestamp = simulation_time;
    collect_telemetry(state);
    telemetry_.timestamp = simulation_time;
    collect_crashes(state, simulation_time);
    collect_transition(transition_phase, simulation_time);
    collect_commands(command_history);
    collect_separation_event(simulation_time);
}

const char* operation_event_name(OperationEventKind kind) noexcept {
    switch (kind) {
    case OperationEventKind::crash: return "Drone crash";
    case OperationEventKind::crash_batch: return "Crash cluster";
    case OperationEventKind::transition_phase: return "Transition phase";
    case OperationEventKind::gate_completed: return "Gate completed";
    case OperationEventKind::command_failed: return "Command failed";
    case OperationEventKind::command_timeout: return "Command timeout";
    case OperationEventKind::separation_warning: return "Separation warning";
    }
    return "Unknown event";
}

}  // namespace drone
