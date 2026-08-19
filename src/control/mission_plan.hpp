#pragma once

#include "control/command_center.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace drone {

struct MissionWaypoint {
    float x = 0.0F;
    float y = 0.0F;
    float altitude = 8.0F;
    float speed = 5.0F;
};

class MissionPlan {
public:
    static constexpr std::size_t maximum_waypoints = 32;

    MissionPlan();

    [[nodiscard]] bool append(MissionWaypoint waypoint) noexcept;
    [[nodiscard]] bool update(std::size_t index,
                              MissionWaypoint waypoint) noexcept;
    [[nodiscard]] bool erase(std::size_t index) noexcept;
    [[nodiscard]] bool move(std::size_t from, std::size_t to) noexcept;
    void clear() noexcept { waypoints_.clear(); }

    [[nodiscard]] std::span<const MissionWaypoint> waypoints() const noexcept {
        return waypoints_;
    }
    [[nodiscard]] static bool valid(MissionWaypoint waypoint) noexcept;

    // Compiles every waypoint to set-speed then gated move-to commands and
    // submits the complete sequence atomically through the R8 queue.
    [[nodiscard]] std::optional<std::vector<std::uint64_t>> execute(
        CommandCenter& center, CommandTarget target,
        std::span<const std::size_t> selection,
        std::size_t drone_count, double simulation_time);

private:
    std::vector<MissionWaypoint> waypoints_;
    std::vector<CommandRequest> command_scratch_;
};

}  // namespace drone
