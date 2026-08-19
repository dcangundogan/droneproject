#include "render/gcs_panel.hpp"

#include "render/live/source.hpp"
#include "render/replay/source.hpp"
#include "render/selection_state.hpp"
#include "render/tactical_map_renderer.hpp"
#include "sim/obstacles.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <limits>
#include <optional>

namespace drone::render {
namespace {

constexpr std::array<double, 5> simulation_speeds{0.25, 0.5, 1.0, 2.0, 4.0};
constexpr const char* simulation_speed_labels[] = {
    "0.25x", "0.5x", "1x", "2x", "4x"};
constexpr std::array<std::uint32_t, 8> group_colors{
    0xFF1AA6FFU, 0xFF42D392U, 0xFFFFC857U, 0xFFEF476FU,
    0xFF9B5DE5U, 0xFF00BBF9U, 0xFFF15BB5U, 0xFF90BE6DU};
constexpr std::array<CommandType, 7> formation_types{
    CommandType::formation_grid, CommandType::formation_circle,
    CommandType::formation_v, CommandType::formation_column,
    CommandType::formation_arrow, CommandType::formation_helix,
    CommandType::formation_rings};
constexpr const char* formation_labels[] = {
    "Grid", "Circle", "V", "Column", "Arrow", "Helix", "Rings"};

ImVec4 status_color(CommandStatus status) {
    if (status == CommandStatus::completed) return {0.25F, 0.82F, 0.55F, 1.0F};
    if (status == CommandStatus::failed) return {0.95F, 0.30F, 0.35F, 1.0F};
    if (status == CommandStatus::executing) return {1.0F, 0.75F, 0.25F, 1.0F};
    return {0.45F, 0.70F, 1.0F, 1.0F};
}

}  // namespace

CommandTarget GcsPanel::active_target() const noexcept {
    return {target_kind_, target_group_, target_drone_};
}

void GcsPanel::draw_target_banner(
    LiveSource* live, const SelectionState& selection,
    CommandTarget target) const {
    ImGui::PushID(static_cast<int>(ImGui::GetCursorPosY()));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.08F, 0.13F, 0.17F, 0.92F));
    if (ImGui::BeginChild("target-banner", ImVec2(0.0F, 42.0F),
                          ImGuiChildFlags_Borders)) {
        ImGui::TextDisabled("ACTIVE TARGET");
        if (target.kind == CommandTargetKind::all) {
            ImGui::SameLine();
            if (live != nullptr) ImGui::Text("All drones (%zu)", live->count());
            else ImGui::TextUnformatted("All drones");
        } else if (target.kind == CommandTargetKind::selection) {
            ImGui::SameLine();
            ImGui::Text("Selection (%zu)", selection.indices().size());
        } else if (target.kind == CommandTargetKind::single) {
            ImGui::SameLine();
            ImGui::Text("Drone %zu", target.drone_index);
        } else {
            const DroneGroup* group = live != nullptr
                ? live->command_center().groups().find(target.group_id) : nullptr;
            ImGui::SameLine();
            if (group != nullptr) {
                ImGui::Text("Group %s (%zu)", group->name.c_str(),
                            group->indices.size());
            } else {
                ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F),
                                   "No group selected");
            }
        }
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    ImGui::PopID();
}

void GcsPanel::draw_target_picker(
    LiveSource* live, const SelectionState& selection) {
    ImGui::SeparatorText("Command target");
    constexpr const char* target_labels[] = {
        "All drones", "Group", "Current selection", "Single drone"};
    int kind = static_cast<int>(target_kind_);
    if (ImGui::Combo("Target", &kind, target_labels, 4)) {
        target_kind_ = static_cast<CommandTargetKind>(kind);
    }
    if (target_kind_ == CommandTargetKind::group) {
        const auto* preview = live != nullptr
            ? live->command_center().groups().find(target_group_) : nullptr;
        if (ImGui::BeginCombo("Group", preview != nullptr
                                             ? preview->name.c_str() : "Select group")) {
            if (live != nullptr) {
                for (const DroneGroup& group :
                     live->command_center().groups().groups()) {
                    const bool selected = group.id == target_group_;
                    if (ImGui::Selectable(group.name.c_str(), selected)) {
                        target_group_ = group.id;
                    }
                    if (selected) ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }
    } else if (target_kind_ == CommandTargetKind::single) {
        int drone = static_cast<int>(std::min<std::size_t>(
            target_drone_, static_cast<std::size_t>(std::numeric_limits<int>::max())));
        if (ImGui::InputInt("Drone", &drone)) {
            target_drone_ = static_cast<std::size_t>(std::max(drone, 0));
        }
    } else if (target_kind_ == CommandTargetKind::selection) {
        ImGui::TextDisabled("%zu selected", selection.indices().size());
    }
    draw_target_banner(live, selection, active_target());
}

void GcsPanel::issue(
    LiveSource* live, const SelectionState& selection, CommandTarget target,
    CommandType type, CommandParameters parameters) {
    if (live == nullptr || !live->commands_available()) {
        std::snprintf(message_.data(), message_.size(),
                      "CPU live backend required for commands");
        return;
    }
    const CommandRequest request{type, target, parameters};
    const auto id = live->issue_command(request, selection.indices());
    if (id.has_value()) {
        std::snprintf(message_.data(), message_.size(), "Queued command %llu",
                      static_cast<unsigned long long>(*id));
    } else {
        std::snprintf(message_.data(), message_.size(), "Command queue is full");
    }
}

void GcsPanel::draw_global_controls(LiveSource* live, ReplaySource* replay) {
    ImGui::SeparatorText("Simulation controls");
    ImGui::TextDisabled("Global time control - not a swarm command");
    if (live != nullptr) {
        bool paused = live->paused();
        if (ImGui::Button(paused ? "Resume live" : "Pause live")) {
            live->set_paused(!paused);
        }
        int speed_index = 2;
        for (int index = 0; index < 5; ++index) {
            if (live->speed() == simulation_speeds[static_cast<std::size_t>(index)]) {
                speed_index = index;
            }
        }
        if (ImGui::Combo("Simulation speed", &speed_index,
                         simulation_speed_labels, 5)) {
            live->set_speed(simulation_speeds[static_cast<std::size_t>(speed_index)]);
        }
    } else if (replay != nullptr) {
        ImGui::TextUnformatted("Replay timing is controlled below the scene.");
    } else {
        ImGui::TextDisabled("No live simulation");
    }
}

void GcsPanel::draw_swarm_commands(
    LiveSource* live, SelectionState& selection, CommandTarget target) {
    draw_target_banner(live, selection, target);
    const bool enabled = live != nullptr && live->commands_available();
    if (!enabled) {
        ImGui::TextColored(ImVec4(1.0F, 0.72F, 0.25F, 1.0F),
                           "Commands unavailable: run --backend cpu");
    }
    ImGui::BeginDisabled(!enabled);
    ImGui::SetNextItemWidth(95.0F);
    ImGui::InputFloat("Takeoff altitude", &takeoff_altitude_, 0.5F, 2.0F, "%.1f m");
    if (ImGui::Button("Take off")) {
        issue(live, selection, target, CommandType::takeoff,
              {.value = takeoff_altitude_});
    }
    ImGui::SameLine();
    if (ImGui::Button("Land")) issue(live, selection, target, CommandType::land);
    ImGui::SameLine();
    if (ImGui::Button("Hold")) issue(live, selection, target, CommandType::hold);
    if (ImGui::Button("Return home")) {
        issue(live, selection, target, CommandType::return_home);
    }

    draw_target_banner(live, selection, target);
    ImGui::InputFloat3("Move XYZ", move_target_.data(), "%.1f");
    if (ImGui::Button("Move to target")) {
        issue(live, selection, target, CommandType::move_to,
              {.x = move_target_[0], .y = move_target_[1], .z = move_target_[2]});
    }
    ImGui::SetNextItemWidth(95.0F);
    ImGui::InputFloat("Altitude", &altitude_, 0.5F, 2.0F, "%.1f m");
    if (ImGui::Button("Set altitude")) {
        issue(live, selection, target, CommandType::set_altitude,
              {.value = altitude_});
    }
    ImGui::SetNextItemWidth(95.0F);
    ImGui::InputFloat("Speed limit", &speed_limit_, 0.25F, 1.0F, "%.2f m/s");
    if (ImGui::Button("Set speed")) {
        issue(live, selection, target, CommandType::set_speed,
              {.value = speed_limit_});
    }

    draw_target_banner(live, selection, target);
    ImGui::Combo("Formation", &formation_index_, formation_labels, 7);
    ImGui::InputFloat("Spacing / radius", &formation_parameter_, 0.5F, 2.0F);
    if (ImGui::Button("Change formation")) {
        issue(live, selection, target,
              formation_types[static_cast<std::size_t>(formation_index_)],
              {.value = formation_parameter_});
    }
    ImGui::EndDisabled();
    if (message_[0] != '\0') ImGui::TextDisabled("%s", message_.data());
}

void GcsPanel::draw_groups(LiveSource* live, SelectionState& selection) {
    if (live == nullptr) {
        ImGui::TextDisabled("Groups require a live source");
        return;
    }
    GroupRegistry& groups = live->command_center().groups();
    groups.trim(live->count());
    const DroneGroup* selected = groups.find(selected_group_);
    if (ImGui::BeginCombo("Selected group", selected != nullptr
                                               ? selected->name.c_str() : "None")) {
        for (const DroneGroup& group : groups.groups()) {
            const bool is_selected = group.id == selected_group_;
            if (ImGui::Selectable(group.name.c_str(), is_selected)) {
                selected_group_ = group.id;
                target_group_ = group.id;
                std::snprintf(group_name_.data(), group_name_.size(), "%s",
                              group.name.c_str());
            }
            if (is_selected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    ImGui::InputTextWithHint("##group-name", "Group name", group_name_.data(),
                             group_name_.size());
    if (ImGui::Button("Create group")) {
        const auto id = groups.create(
            group_name_.data(), group_colors[color_index_++ % group_colors.size()]);
        if (id.has_value()) {
            selected_group_ = *id;
            target_group_ = *id;
        }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(selected == nullptr);
    if (ImGui::Button("Rename")) {
        static_cast<void>(groups.rename(selected_group_, group_name_.data()));
    }
    if (ImGui::Button("Assign selection")) {
        static_cast<void>(groups.assign(
            selected_group_, selection.indices(), live->count()));
    }
    ImGui::SameLine();
    if (ImGui::Button("Unassign")) {
        static_cast<void>(groups.unassign(selected_group_, selection.indices()));
    }
    if (ImGui::Button("Select group")) {
        const DroneGroup* group = groups.find(selected_group_);
        if (group != nullptr) selection.set(group->indices);
    }
    ImGui::SameLine();
    if (ImGui::Button("Delete group")) {
        static_cast<void>(groups.erase(selected_group_));
        if (target_group_ == selected_group_) target_group_ = 0;
        selected_group_ = 0;
    }
    ImGui::EndDisabled();

    selected = groups.find(selected_group_);
    if (selected != nullptr) {
        ImGui::Text("Members %zu", selected->indices.size());
    }
}

void GcsPanel::draw_history(const LiveSource* live) const {
    if (live == nullptr) {
        ImGui::TextDisabled("No live command history");
        return;
    }
    const auto& history = live->command_center().history();
    ImGui::Text("Bounded history %zu / %zu", history.size(),
                CommandCenter::maximum_history);
    ImGui::BeginChild("command-history", ImVec2(0.0F, 0.0F),
                      ImGuiChildFlags_Borders);
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(history.size()));
    while (clipper.Step()) {
        for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row) {
            const std::size_t index = history.size() - 1U -
                static_cast<std::size_t>(row);
            const CommandRecord& record = history[index];
            ImGui::PushID(static_cast<int>(record.id));
            ImGui::TextColored(status_color(record.status), "%s",
                               CommandCenter::status_name(record.status).data());
            ImGui::SameLine();
            ImGui::Text("#%llu %s", static_cast<unsigned long long>(record.id),
                        CommandCenter::type_name(record.type).data());
            ImGui::TextDisabled("%s | %zu drones | t=%.2f",
                                record.target_label.c_str(), record.affected_count,
                                record.issued_at);
            if (!record.failure.empty()) {
                ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "%s",
                                   record.failure.c_str());
            }
            ImGui::Separator();
            ImGui::PopID();
        }
    }
    ImGui::EndChild();
}

void GcsPanel::draw_mission(
    LiveSource* live, ReplaySource* replay, SelectionState& selection,
    TacticalMapRenderer& tactical_map, float world_size) {
    draw_target_picker(live, selection);
    if (map_world_size_ != world_size) {
        map_world_size_ = world_size;
        map_view_.reset(world_size);
    }

    ImGui::SeparatorText("Tactical map");
    if (ImGui::Button(waypoint_add_mode_ ? "Adding waypoints" : "Select drones")) {
        waypoint_add_mode_ = !waypoint_add_mode_;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset map")) map_view_.reset(world_size);
    ImGui::SameLine();
    ImGui::TextDisabled("RMB pan | wheel zoom");

    const FrameView frame = replay != nullptr
        ? replay->current() : (live != nullptr ? live->current() : FrameView{});
    const std::optional<DeviceSwarmView> device = live != nullptr
        ? live->device_state() : std::nullopt;
    const GroupRegistry* groups = live != nullptr
        ? &live->command_center().groups() : nullptr;
    ImVec2 canvas = ImGui::GetContentRegionAvail();
    canvas.y = std::clamp(canvas.y * 0.48F, 180.0F, 300.0F);
    canvas.x = std::max(canvas.x, 1.0F);
    const ImGuiIO& io = ImGui::GetIO();
    tactical_map.render(
        frame, device, groups, selection, map_view_,
        std::max(1, static_cast<int>(canvas.x * io.DisplayFramebufferScale.x)),
        std::max(1, static_cast<int>(canvas.y * io.DisplayFramebufferScale.y)),
        std::max(1, static_cast<int>(io.DisplaySize.x * io.DisplayFramebufferScale.x)),
        std::max(1, static_cast<int>(io.DisplaySize.y * io.DisplayFramebufferScale.y)),
        ImGui::GetTime());
    ImGui::Image(
        static_cast<ImTextureID>(tactical_map.texture()), canvas,
        ImVec2(0.0F, 1.0F), ImVec2(1.0F, 0.0F));
    const ImVec2 map_min = ImGui::GetItemRectMin();
    const ImVec2 map_max = ImGui::GetItemRectMax();
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRect(map_min, map_max, IM_COL32(80, 120, 145, 255));

    const auto map_point = [&](float x, float y) {
        const glm::vec2 local = map_view_.world_to_screen({x, y}, {canvas.x, canvas.y});
        return ImVec2(map_min.x + local.x, map_min.y + local.y);
    };
    const float half_world = world_size * 0.5F;
    const ImVec2 bounds_min = map_point(-half_world, half_world);
    const ImVec2 bounds_max = map_point(half_world, -half_world);
    draw->AddRect(bounds_min, bounds_max, IM_COL32(100, 145, 165, 190));

    const std::vector<Obstacle>* obstacles = live != nullptr
        ? &live->obstacles() : (replay != nullptr ? &replay->obstacles() : nullptr);
    if (obstacles != nullptr) {
        const float pixels_per_meter = canvas.x / map_view_.visible_width();
        for (const Obstacle& obstacle : *obstacles) {
            const ImVec2 center = map_point(obstacle.center.x, obstacle.center.y);
            if (obstacle.type == ObstacleType::box) {
                const ImVec2 radius{
                    obstacle.extents.x * pixels_per_meter,
                    obstacle.extents.y * pixels_per_meter};
                draw->AddRect(
                    {center.x - radius.x, center.y - radius.y},
                    {center.x + radius.x, center.y + radius.y},
                    IM_COL32(235, 126, 80, 220), 0.0F, 0, 1.5F);
            } else {
                draw->AddCircle(
                    center, std::max(obstacle.radius * pixels_per_meter, 2.0F),
                    IM_COL32(235, 126, 80, 220), 12, 1.5F);
            }
        }
    }
    const auto waypoints = mission_.waypoints();
    for (std::size_t index = 0; index < waypoints.size(); ++index) {
        const ImVec2 point = map_point(waypoints[index].x, waypoints[index].y);
        if (index != 0) {
            const ImVec2 previous = map_point(
                waypoints[index - 1].x, waypoints[index - 1].y);
            draw->AddLine(previous, point, IM_COL32(86, 213, 255, 220), 2.0F);
        }
        draw->AddCircleFilled(point, 4.0F, IM_COL32(86, 213, 255, 255));
        char label[16]{};
        std::snprintf(label, sizeof(label), "%zu", index + 1U);
        draw->AddText({point.x + 6.0F, point.y - 7.0F},
                      IM_COL32(220, 245, 255, 255), label);
    }

    if (ImGui::IsItemHovered()) {
        const ImVec2 mouse = ImGui::GetMousePos();
        const glm::vec2 local{mouse.x - map_min.x, mouse.y - map_min.y};
        if (io.MouseWheel != 0.0F) {
            map_view_.zoom(io.MouseWheel, local, {canvas.x, canvas.y});
        }
        if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
            map_view_.pan(io.MouseDelta.x, io.MouseDelta.y, canvas.x, canvas.y);
        }
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            if (waypoint_add_mode_) {
                const glm::vec2 world = map_view_.screen_to_world(
                    local, {canvas.x, canvas.y});
                if (!mission_.append({world.x, world.y,
                                      waypoint_altitude_, waypoint_speed_})) {
                    std::snprintf(message_.data(), message_.size(),
                                  "Waypoint is invalid or mission is full");
                }
            } else {
                const float normalized_x = local.x / canvas.x;
                const float normalized_y = local.y / canvas.y;
                const auto picked = tactical_map.pick(normalized_x, normalized_y);
                if (picked.has_value()) selection.select_only(*picked);
            }
        }
    }

    if (groups != nullptr && !groups->groups().empty()) {
        const DroneGroup* selected = groups->find(selected_group_);
        if (ImGui::BeginCombo("Map group", selected != nullptr
                                              ? selected->name.c_str() : "Select")) {
            for (const DroneGroup& group : groups->groups()) {
                const bool active = group.id == selected_group_;
                if (ImGui::Selectable(group.name.c_str(), active)) {
                    selected_group_ = group.id;
                    target_group_ = group.id;
                    selection.set(group.indices);
                }
            }
            ImGui::EndCombo();
        }
    }

    ImGui::SeparatorText("Waypoint mission");
    ImGui::SetNextItemWidth(105.0F);
    ImGui::InputFloat("Altitude##waypoint", &waypoint_altitude_, 0.5F, 2.0F, "%.1f m");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(105.0F);
    ImGui::InputFloat("Speed##waypoint", &waypoint_speed_, 0.25F, 1.0F, "%.2f m/s");
    std::optional<std::size_t> erase_waypoint;
    std::optional<std::pair<std::size_t, std::size_t>> move_waypoint;
    for (std::size_t index = 0; index < mission_.waypoints().size(); ++index) {
        MissionWaypoint waypoint = mission_.waypoints()[index];
        ImGui::PushID(static_cast<int>(index));
        ImGui::SetNextItemWidth(std::max(120.0F, ImGui::GetContentRegionAvail().x - 118.0F));
        float values[]{waypoint.x, waypoint.y, waypoint.altitude, waypoint.speed};
        if (ImGui::InputFloat4("##waypoint", values, "%.1f")) {
            static_cast<void>(mission_.update(
                index, {values[0], values[1], values[2], values[3]}));
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Up") && index > 0) {
            move_waypoint = {{index, index - 1U}};
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Down") && index + 1U < mission_.waypoints().size()) {
            move_waypoint = {{index, index + 1U}};
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("X")) erase_waypoint = index;
        ImGui::PopID();
    }
    if (move_waypoint.has_value()) {
        static_cast<void>(mission_.move(
            move_waypoint->first, move_waypoint->second));
    }
    if (erase_waypoint.has_value()) {
        static_cast<void>(mission_.erase(*erase_waypoint));
    }
    if (ImGui::Button("Add waypoint at map centre")) {
        const glm::vec2 center = map_view_.center();
        static_cast<void>(mission_.append(
            {center.x, center.y, waypoint_altitude_, waypoint_speed_}));
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear mission")) mission_.clear();

    draw_target_banner(live, selection, active_target());
    const bool can_execute = live != nullptr && live->commands_available() &&
                             !mission_.waypoints().empty();
    ImGui::BeginDisabled(!can_execute);
    if (ImGui::Button("EXECUTE MISSION")) {
        auto ids = live->issue_mission(mission_, active_target(), selection.indices());
        if (ids.has_value()) {
            mission_command_ids_ = std::move(*ids);
            std::snprintf(message_.data(), message_.size(),
                          "Queued %zu waypoints as %zu gated commands",
                          mission_.waypoints().size(), mission_command_ids_.size());
        } else {
            std::snprintf(message_.data(), message_.size(),
                          "Mission queue has insufficient capacity");
        }
    }
    ImGui::EndDisabled();
    if (!can_execute && live != nullptr && !live->commands_available()) {
        ImGui::TextDisabled("CPU live backend required for mission execution");
    }
    if (!mission_command_ids_.empty() && live != nullptr) {
        std::size_t completed = 0;
        for (const CommandRecord& record : live->command_center().history()) {
            if (std::find(mission_command_ids_.begin(), mission_command_ids_.end(),
                          record.id) != mission_command_ids_.end() &&
                record.status == CommandStatus::completed) {
                ++completed;
            }
        }
        ImGui::Text("Mission progress %zu / %zu commands", completed,
                    mission_command_ids_.size());
    }
    if (message_[0] != '\0') ImGui::TextDisabled("%s", message_.data());
}

void GcsPanel::draw(
    LiveSource* live, ReplaySource* replay, SelectionState& selection,
    const HudRect& rect, float origin_x, float origin_y,
    TacticalMapRenderer& tactical_map, float world_size,
    bool& visible) {
    ImGui::SetNextWindowPos(
        ImVec2(origin_x + rect.x, origin_y + rect.y), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(rect.width, rect.height), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.92F);
    constexpr ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
    if (!ImGui::Begin("Ground Control Station", &visible, flags)) {
        ImGui::End();
        return;
    }
    constexpr const char* section_labels[] = {
        "OVERVIEW", "SWARM", "DRONES", "MISSION", "TELEMETRY", "EVENTS"};
    ImGui::SetNextItemWidth(150.0F);
    ImGui::Combo("Section", &section_index_, section_labels, 6);
    ImGui::Separator();
    switch (section_index_) {
        case 0:
            ImGui::Text("Backend %s | Drones %zu", live != nullptr
                ? live->backend_label().data() : (replay != nullptr ? "replay" : "none"),
                live != nullptr ? live->count() : 0U);
            ImGui::Text("Mission %.2f s | Selected %zu | Pending %zu",
                live != nullptr ? live->time() : 0.0, selection.indices().size(),
                live != nullptr ? live->command_center().pending_count() : 0U);
            draw_global_controls(live, replay);
            break;
        case 1:
            draw_target_picker(live, selection);
            draw_swarm_commands(live, selection, active_target());
            break;
        case 2:
            ImGui::Text("Selection %zu", selection.indices().size());
            draw_groups(live, selection);
            break;
        case 3:
            draw_mission(live, replay, selection, tactical_map, world_size);
            break;
        case 4:
            ImGui::TextDisabled("Telemetry aggregation arrives in R10.");
            break;
        case 5:
            ImGui::TextDisabled("Event stream and recording arrive in R10.");
            break;
        default:
            section_index_ = 0;
            break;
    }
    ImGui::End();
}

void GcsPanel::draw_memberships(
    const LiveSource* live, std::size_t drone_index) const {
    ImGui::TextUnformatted("Groups");
    bool any = false;
    if (live != nullptr) {
        for (const DroneGroup& group : live->command_center().groups().groups()) {
            if (!std::binary_search(
                    group.indices.begin(), group.indices.end(), drone_index)) {
                continue;
            }
            ImGui::SameLine();
            ImGui::Text("%s%s", any ? "," : "", group.name.c_str());
            any = true;
        }
    }
    if (!any) {
        ImGui::SameLine();
        ImGui::TextDisabled("None");
    }
}

void GcsPanel::draw_drone_controls(
    LiveSource* live, SelectionState& selection, std::size_t drone_index) {
    ImGui::SeparatorText("Drone commands");
    const CommandTarget target{CommandTargetKind::single, 0, drone_index};
    draw_target_banner(live, selection, target);
    const bool enabled = live != nullptr && live->commands_available();
    ImGui::BeginDisabled(!enabled);
    if (ImGui::Button("Take off##drone")) {
        issue(live, selection, target, CommandType::takeoff,
              {.value = takeoff_altitude_});
    }
    ImGui::SameLine();
    if (ImGui::Button("Land##drone")) issue(live, selection, target, CommandType::land);
    ImGui::SameLine();
    if (ImGui::Button("Hold##drone")) issue(live, selection, target, CommandType::hold);
    if (ImGui::Button("Return home##drone")) {
        issue(live, selection, target, CommandType::return_home);
    }
    ImGui::SetNextItemWidth(100.0F);
    ImGui::InputFloat("Altitude##drone", &altitude_, 0.5F, 2.0F, "%.1f");
    ImGui::SameLine();
    if (ImGui::Button("Set##altitude")) {
        issue(live, selection, target, CommandType::set_altitude,
              {.value = altitude_});
    }
    ImGui::SetNextItemWidth(100.0F);
    ImGui::InputFloat("Speed##drone", &speed_limit_, 0.25F, 1.0F, "%.2f");
    ImGui::SameLine();
    if (ImGui::Button("Set##speed")) {
        issue(live, selection, target, CommandType::set_speed,
              {.value = speed_limit_});
    }
    ImGui::EndDisabled();
    if (!enabled) ImGui::TextDisabled("CPU live backend required");
}

}  // namespace drone::render
