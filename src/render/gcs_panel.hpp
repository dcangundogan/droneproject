#pragma once

#include "control/command_center.hpp"
#include "control/mission_plan.hpp"
#include "control/operations_monitor.hpp"
#include "render/gcs_feedback.hpp"
#include "render/hud_layout.hpp"
#include "render/tactical_map_model.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace drone::render {

class LiveSource;
class ReplaySource;
class Camera;
class SelectionState;
class TacticalMapRenderer;

class GcsPanel {
public:
    void set_section(int section) noexcept {
        section_index_ = section >= 0 && section < 6 ? section : 0;
    }
    void draw(LiveSource* live, ReplaySource* replay,
              SelectionState& selection, const HudRect& rect,
              float origin_x, float origin_y, TacticalMapRenderer& tactical_map,
              float world_size, Camera& camera,
              bool& visible);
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
    // One row of the event stream, shared by the alert lane and the full log.
    void draw_event_row(const OperationEvent& event, LiveSource* live,
                        SelectionState& selection, Camera& camera);
    void report_group(double now, bool succeeded, std::string text,
                      const GroupRegistry& groups);
    void draw_history(const LiveSource* live) const;
    void draw_mission(LiveSource* live, ReplaySource* replay,
                      SelectionState& selection,
                      TacticalMapRenderer& tactical_map, float world_size);
    void draw_telemetry(const LiveSource* live);
    void draw_events(LiveSource* live, SelectionState& selection,
                     Camera& camera);
    // The section is carried explicitly because the same helper serves the
    // SWARM section and the drone inspector, and feedback that appears in a
    // window the operator is not looking at is not feedback.
    void issue(LiveSource* live, const SelectionState& selection,
               CommandTarget target, GcsSection section, CommandType type,
               CommandParameters parameters = {});
    void draw_feedback(GcsSection section) const;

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
    std::array<char, 160> command_sidecar_path_{
        'c','o','m','m','a','n','d','-','s','e','s','s','i','o','n','.',
        'j','s','o','n','l','\0'};
    std::array<std::array<char, 96>, 10> telemetry_lines_{};
    double telemetry_cache_timestamp_ = -1.0;
    bool telemetry_cache_warning_ = false;
    MissionPlan mission_;
    TacticalMapView map_view_;
    std::vector<std::uint64_t> mission_command_ids_;
    float map_world_size_ = 0.0F;
    float waypoint_altitude_ = 8.0F;
    float waypoint_speed_ = 5.0F;
    bool waypoint_add_mode_ = false;
    FeedbackLog feedback_;
};

}  // namespace drone::render
