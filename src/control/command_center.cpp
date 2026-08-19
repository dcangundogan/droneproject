#include "control/command_center.hpp"

#include "sim/simulation.hpp"

#include <algorithm>
#include <numeric>
#include <utility>

namespace drone {

namespace {

bool terminal(CommandStatus status) noexcept {
    return status == CommandStatus::completed || status == CommandStatus::failed;
}

Simulation::FormationKind formation_kind(CommandType type) {
    switch (type) {
    case CommandType::formation_grid: return Simulation::FormationKind::grid;
    case CommandType::formation_circle: return Simulation::FormationKind::circle;
    case CommandType::formation_v: return Simulation::FormationKind::v;
    case CommandType::formation_column: return Simulation::FormationKind::column;
    case CommandType::formation_arrow: return Simulation::FormationKind::arrow;
    case CommandType::formation_helix: return Simulation::FormationKind::helix;
    case CommandType::formation_rings: return Simulation::FormationKind::rings;
    default: return Simulation::FormationKind::grid;
    }
}

bool is_formation(CommandType type) noexcept {
    return type >= CommandType::formation_grid &&
           type <= CommandType::formation_rings;
}

}  // namespace

std::string_view CommandCenter::type_name(CommandType type) noexcept {
    switch (type) {
    case CommandType::takeoff: return "Take off";
    case CommandType::land: return "Land";
    case CommandType::hold: return "Hold";
    case CommandType::move_to: return "Move to";
    case CommandType::set_altitude: return "Set altitude";
    case CommandType::set_speed: return "Set speed";
    case CommandType::formation_grid: return "Grid";
    case CommandType::formation_circle: return "Circle";
    case CommandType::formation_v: return "V";
    case CommandType::formation_column: return "Column";
    case CommandType::formation_arrow: return "Arrow";
    case CommandType::formation_helix: return "Helix";
    case CommandType::formation_rings: return "Rings";
    case CommandType::return_home: return "Return home";
    }
    return "Unknown";
}

std::string_view CommandCenter::status_name(CommandStatus status) noexcept {
    switch (status) {
    case CommandStatus::queued: return "QUEUED";
    case CommandStatus::executing: return "EXECUTING";
    case CommandStatus::completed: return "COMPLETED";
    case CommandStatus::failed: return "FAILED";
    }
    return "UNKNOWN";
}

std::vector<std::size_t> CommandCenter::resolve(
    const CommandTarget& target, std::span<const std::size_t> selection,
    std::size_t drone_count) const {
    std::vector<std::size_t> result;
    if (target.kind == CommandTargetKind::all) {
        result.resize(drone_count);
        std::iota(result.begin(), result.end(), std::size_t{0});
    } else if (target.kind == CommandTargetKind::group) {
        const DroneGroup* group = groups_.find(target.group_id);
        if (group != nullptr) result = group->indices;
    } else if (target.kind == CommandTargetKind::selection) {
        result.assign(selection.begin(), selection.end());
    } else if (target.drone_index < drone_count) {
        result.push_back(target.drone_index);
    }
    result.erase(
        std::remove_if(result.begin(), result.end(),
                       [drone_count](std::size_t index) {
                           return index >= drone_count;
                       }),
        result.end());
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

std::string CommandCenter::target_label(const CommandTarget& target) const {
    if (target.kind == CommandTargetKind::all) return "All drones";
    if (target.kind == CommandTargetKind::selection) return "Current selection";
    if (target.kind == CommandTargetKind::single) {
        return "Drone " + std::to_string(target.drone_index);
    }
    const DroneGroup* group = groups_.find(target.group_id);
    return group != nullptr ? "Group " + group->name : "Missing group";
}

bool CommandCenter::make_history_room() noexcept {
    while (history_.size() >= maximum_history && !history_.empty() &&
           terminal(history_.front().status)) {
        history_.pop_front();
    }
    return history_.size() < maximum_history;
}

std::optional<std::uint64_t> CommandCenter::issue(
    const CommandRequest& request, std::span<const std::size_t> selection,
    std::size_t drone_count, double simulation_time) {
    if (pending_count() >= maximum_pending || !make_history_room()) {
        return std::nullopt;
    }
    PendingCommand pending;
    pending.id = next_id_++;
    pending.indices = resolve(request.target, selection, drone_count);
    configure_pending(pending, request.type, request.parameters);

    CommandRecord record;
    record.id = pending.id;
    record.issued_at = simulation_time;
    record.type = request.type;
    record.target = request.target;
    record.parameters = request.parameters;
    record.affected_count = pending.indices.size();
    record.target_label = target_label(request.target);
    history_.push_back(std::move(record));
    pending_.push_back(std::move(pending));
    return history_.back().id;
}

void CommandCenter::configure_pending(
    PendingCommand& pending, CommandType type,
    const CommandParameters& parameters) const noexcept {
    if (type == CommandType::takeoff || type == CommandType::land) {
        pending.gate.kind = CompletionGateKind::altitude;
        pending.gate.altitude = type == CommandType::land
            ? 0.1F : parameters.value;
        pending.gate.altitude_tolerance = type == CommandType::land
            ? 0.6F : 1.0F;
        pending.gate.include_unarmed = type == CommandType::land;
    } else if (type == CommandType::set_speed) {
        pending.gate.kind = CompletionGateKind::immediate;
    } else if (is_formation(type)) {
        pending.gate.kind = CompletionGateKind::transition;
        pending.timeout = 60.0;
    } else {
        pending.gate.kind = CompletionGateKind::targets;
        pending.gate.include_unarmed = type == CommandType::hold;
    }
}

std::optional<std::vector<std::uint64_t>> CommandCenter::issue_sequence(
    std::span<const CommandRequest> requests,
    std::span<const std::size_t> selection,
    std::size_t drone_count, double simulation_time) {
    if (requests.empty() || requests.size() > maximum_pending - pending_count()) {
        return std::nullopt;
    }
    while (history_.size() + requests.size() > maximum_history &&
           !history_.empty() && terminal(history_.front().status)) {
        history_.pop_front();
    }
    if (history_.size() + requests.size() > maximum_history) {
        return std::nullopt;
    }

    std::vector<PendingCommand> prepared;
    std::vector<CommandRecord> records;
    std::vector<std::uint64_t> ids;
    prepared.reserve(requests.size());
    records.reserve(requests.size());
    ids.reserve(requests.size());
    std::uint64_t id = next_id_;
    for (const CommandRequest& request : requests) {
        PendingCommand pending;
        pending.id = id;
        pending.indices = resolve(request.target, selection, drone_count);
        configure_pending(pending, request.type, request.parameters);

        CommandRecord record;
        record.id = id;
        record.issued_at = simulation_time;
        record.type = request.type;
        record.target = request.target;
        record.parameters = request.parameters;
        record.affected_count = pending.indices.size();
        record.target_label = target_label(request.target);
        prepared.push_back(std::move(pending));
        records.push_back(std::move(record));
        ids.push_back(id++);
    }
    for (std::size_t index = 0; index < prepared.size(); ++index) {
        history_.push_back(std::move(records[index]));
        pending_.push_back(std::move(prepared[index]));
    }
    next_id_ = id;
    return ids;
}

CommandRecord* CommandCenter::find_record(std::uint64_t id) noexcept {
    const auto found = std::find_if(
        history_.begin(), history_.end(),
        [id](const CommandRecord& record) { return record.id == id; });
    return found == history_.end() ? nullptr : &*found;
}

void CommandCenter::execute(
    Simulation& simulation, PendingCommand& pending, CommandRecord& record) {
    const auto indices = std::span<const std::size_t>{pending.indices};
    const auto& parameters = record.parameters;
    if (record.type == CommandType::takeoff) {
        simulation.takeoff(indices, parameters.value);
    } else if (record.type == CommandType::land) {
        simulation.land(indices);
    } else if (record.type == CommandType::hold) {
        simulation.hold_position(indices);
    } else if (record.type == CommandType::move_to) {
        simulation.set_waypoint(indices, parameters.x, parameters.y, parameters.z);
    } else if (record.type == CommandType::set_altitude) {
        simulation.set_altitude(indices, parameters.value);
    } else if (record.type == CommandType::set_speed) {
        simulation.set_speed_limit(indices, parameters.value);
    } else if (is_formation(record.type)) {
        simulation.set_formation(
            indices, formation_kind(record.type), parameters.value);
    } else {
        simulation.return_home(indices);
    }
}

void CommandCenter::finish(
    PendingCommand& pending, CommandStatus status, double simulation_time,
    std::string failure) {
    CommandRecord* record = find_record(pending.id);
    if (record != nullptr) {
        record->status = status;
        record->finished_at = simulation_time;
        record->failure = std::move(failure);
    }
    active_.reset();
}

void CommandCenter::tick(Simulation& simulation, double simulation_time) {
    if (!active_.has_value()) {
        if (pending_.empty()) return;
        active_ = std::move(pending_.front());
        pending_.pop_front();
        CommandRecord* record = find_record(active_->id);
        if (record == nullptr) {
            active_.reset();
            return;
        }
        record->status = CommandStatus::executing;
        record->started_at = simulation_time;
        if (active_->indices.empty()) {
            finish(*active_, CommandStatus::failed, simulation_time,
                   "target resolved to no drones");
            return;
        }
        execute(simulation, *active_, *record);
        active_->just_started = true;
        return;
    }

    PendingCommand& pending = *active_;
    CommandRecord* record = find_record(pending.id);
    if (record == nullptr) {
        active_.reset();
        return;
    }
    if (pending.just_started) pending.just_started = false;
    const CompletionResult completion = completion_reached(
        simulation.state(), pending.indices, pending.gate,
        simulation.transition_phase() != Simulation::TransitionPhase::none);
    if (!completion.saw_active) {
        finish(pending, CommandStatus::failed, simulation_time,
               "target contains no active drones");
    } else if (completion.reached) {
        finish(pending, CommandStatus::completed, simulation_time);
    } else if (simulation_time - record->started_at >= pending.timeout) {
        finish(pending, CommandStatus::failed, simulation_time,
               "completion gate timed out");
    }
}

}  // namespace drone
