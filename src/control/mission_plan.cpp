#include "control/mission_plan.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

MissionPlan::MissionPlan() {
    waypoints_.reserve(maximum_waypoints);
    command_scratch_.reserve(maximum_waypoints * 2U);
}

bool MissionPlan::valid(MissionWaypoint waypoint) noexcept {
    return std::isfinite(waypoint.x) && std::isfinite(waypoint.y) &&
           std::isfinite(waypoint.altitude) &&
           std::isfinite(waypoint.speed) && waypoint.altitude > 0.0F &&
           waypoint.speed > 0.0F;
}

bool MissionPlan::append(MissionWaypoint waypoint) noexcept {
    if (waypoints_.size() >= maximum_waypoints || !valid(waypoint)) {
        return false;
    }
    waypoints_.push_back(waypoint);
    return true;
}

bool MissionPlan::update(
    std::size_t index, MissionWaypoint waypoint) noexcept {
    if (index >= waypoints_.size() || !valid(waypoint)) return false;
    waypoints_[index] = waypoint;
    return true;
}

bool MissionPlan::erase(std::size_t index) noexcept {
    if (index >= waypoints_.size()) return false;
    waypoints_.erase(waypoints_.begin() + static_cast<std::ptrdiff_t>(index));
    return true;
}

bool MissionPlan::move(std::size_t from, std::size_t to) noexcept {
    if (from >= waypoints_.size() || to >= waypoints_.size()) return false;
    if (from == to) return true;
    const MissionWaypoint waypoint = waypoints_[from];
    waypoints_.erase(waypoints_.begin() + static_cast<std::ptrdiff_t>(from));
    waypoints_.insert(
        waypoints_.begin() + static_cast<std::ptrdiff_t>(to), waypoint);
    return true;
}

std::optional<std::vector<std::uint64_t>> MissionPlan::execute(
    CommandCenter& center, CommandTarget target,
    std::span<const std::size_t> selection,
    std::size_t drone_count, double simulation_time) {
    if (waypoints_.empty()) return std::nullopt;
    command_scratch_.clear();
    for (const MissionWaypoint& waypoint : waypoints_) {
        command_scratch_.push_back({
            CommandType::set_speed, target, {.value = waypoint.speed}});
        command_scratch_.push_back({
            CommandType::move_to, target,
            {.x = waypoint.x, .y = waypoint.y, .z = waypoint.altitude}});
    }
    return center.issue_sequence(
        command_scratch_, selection, drone_count, simulation_time);
}

}  // namespace drone
