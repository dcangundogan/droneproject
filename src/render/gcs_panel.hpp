#pragma once

#include "control/command_center.hpp"
#include "render/hud_layout.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace drone::render {

class LiveSource;
class ReplaySource;
class SelectionState;

class GcsPanel {
public:
    void draw(LiveSource* live, ReplaySource* replay,
              SelectionState& selection, const HudRect& rect,
              float origin_x, float origin_y, bool& visible);
    void draw_drone_controls(
        LiveSource* live, SelectionState& selection, std::size_t drone_index);
    void draw_memberships(const LiveSource* live, std::size_t drone_index) const;

private:
    [[nodiscard]] CommandTarget active_target() const noexcept;
    void draw_target_picker(LiveSource* live, const SelectionState& selection);
    void draw_target_banner(LiveSource* live, const SelectionState& selection,
                            CommandTarget target) const;
    void draw_global_controls(LiveSource* live, ReplaySource* replay);
    void draw_swarm_commands(LiveSource* live, SelectionState& selection,
                             CommandTarget target);
    void draw_groups(LiveSource* live, SelectionState& selection);
    void draw_history(const LiveSource* live) const;
    void issue(LiveSource* live, const SelectionState& selection,
               CommandTarget target, CommandType type,
               CommandParameters parameters = {});

    CommandTargetKind target_kind_ = CommandTargetKind::all;
    GroupId target_group_ = 0;
    std::size_t target_drone_ = 0;
    GroupId selected_group_ = 0;
    std::array<char, 48> group_name_{};
    float takeoff_altitude_ = 8.0F;
    std::array<float, 3> move_target_{0.0F, 0.0F, 8.0F};
    float altitude_ = 8.0F;
    float speed_limit_ = 5.0F;
    float formation_parameter_ = 0.0F;
    int formation_index_ = 0;
    int section_index_ = 0;
    std::size_t color_index_ = 0;
    std::array<char, 96> message_{};
};

}  // namespace drone::render
