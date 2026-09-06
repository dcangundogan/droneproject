#pragma once

#include "control/completion_gate.hpp"
#include "control/group_registry.hpp"
#include "sim/control_surface.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace drone {

enum class CommandType {
    takeoff,
    land,
    hold,
    move_to,
    set_altitude,
    set_speed,
    formation_grid,
    formation_circle,
    formation_v,
    formation_column,
    formation_arrow,
    formation_helix,
    formation_rings,
    return_home,
};

enum class CommandStatus { queued, executing, completed, failed, aborted };
enum class CommandTargetKind { all, group, selection, single };
enum class CommandPriority { normal, immediate };

struct CommandTarget {
    CommandTargetKind kind = CommandTargetKind::all;
    GroupId group_id = 0;
    std::size_t drone_index = 0;
};

struct CommandParameters {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float value = 0.0F;
};

struct CommandRequest {
    CommandType type = CommandType::hold;
    CommandTarget target;
    CommandParameters parameters;
    CommandPriority priority = CommandPriority::normal;
};

struct CommandRecord {
    std::uint64_t id = 0;
    double issued_at = 0.0;
    double started_at = 0.0;
    double finished_at = 0.0;
    CommandType type = CommandType::hold;
    CommandTarget target;
    CommandParameters parameters;
    CommandStatus status = CommandStatus::queued;
    std::size_t affected_count = 0;
    std::string target_label;
    std::string failure;
};

class CommandCenter {
public:
    static constexpr std::size_t maximum_pending = 64;
    static constexpr std::size_t maximum_history = 256;

    [[nodiscard]] std::optional<std::uint64_t> issue(
        const CommandRequest& request,
        std::span<const std::size_t> selection,
        std::size_t drone_count, double simulation_time);
    // Atomically resolves and appends a command sequence. Either every request
    // is queued, or the center remains unchanged.
    [[nodiscard]] std::optional<std::vector<std::uint64_t>> issue_sequence(
        std::span<const CommandRequest> requests,
        std::span<const std::size_t> selection,
        std::size_t drone_count, double simulation_time);
    void tick(ISwarmControl& simulation, double simulation_time);

    void abort_all(ISwarmControl& simulation, double simulation_time);
    [[nodiscard]] bool abort(std::uint64_t id, ISwarmControl& simulation,
                             double simulation_time);

    // Both index vectors come from resolve() and are sorted and unique.
    [[nodiscard]] static bool disjoint(
        const std::vector<std::size_t>& lhs,
        const std::vector<std::size_t>& rhs) noexcept;

    [[nodiscard]] GroupRegistry& groups() noexcept { return groups_; }
    [[nodiscard]] const GroupRegistry& groups() const noexcept { return groups_; }
    [[nodiscard]] const std::deque<CommandRecord>& history() const noexcept {
        return history_;
    }
    [[nodiscard]] std::size_t pending_count() const noexcept {
        return pending_.size() + active_.size();
    }

    [[nodiscard]] static std::string_view type_name(CommandType type) noexcept;
    [[nodiscard]] static std::string_view status_name(CommandStatus status) noexcept;

private:
    struct PendingCommand {
        std::uint64_t id = 0;
        std::vector<std::size_t> indices;
        CompletionGate gate;
        double timeout = 30.0;
        bool just_started = true;
        CommandPriority priority = CommandPriority::normal;
    };

    [[nodiscard]] std::vector<std::size_t> resolve(
        const CommandTarget& target,
        std::span<const std::size_t> selection,
        std::size_t drone_count) const;
    [[nodiscard]] std::string target_label(const CommandTarget& target) const;
    [[nodiscard]] CommandRecord* find_record(std::uint64_t id) noexcept;
    void configure_pending(PendingCommand& pending,
                           CommandType type,
                           const CommandParameters& parameters) const noexcept;
    void execute(ISwarmControl& simulation, PendingCommand& pending,
                 CommandRecord& record);
    void finish(PendingCommand& pending, CommandStatus status,
                double simulation_time, std::string failure = {});
    // Removes from active_ every command whose record has left `executing`.
    void drop_finished();
    [[nodiscard]] bool make_history_room() noexcept;

    GroupRegistry groups_;
    std::deque<CommandRecord> history_;
    std::deque<PendingCommand> pending_;
    // One in-flight command per drone, not one globally: every command in
    // active_ has an index set disjoint from all the others.
    std::vector<PendingCommand> active_;
    std::uint64_t next_id_ = 1;
};

}  // namespace drone
