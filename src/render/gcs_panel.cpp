#include "render/gcs_panel.hpp"

#include "render/live/source.hpp"
#include "render/replay/source.hpp"
#include "render/selection_state.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <limits>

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

void GcsPanel::draw(
    LiveSource* live, ReplaySource* replay, SelectionState& selection,
    const HudRect& rect, float origin_x, float origin_y, bool& visible) {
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
    if (ImGui::BeginTabBar("gcs-sections")) {
        if (ImGui::BeginTabItem("OVERVIEW")) {
            ImGui::Text("Backend %s", live != nullptr
                ? live->backend_label().data() : (replay != nullptr ? "replay" : "none"));
            ImGui::Text("Drones %zu", live != nullptr ? live->count() : 0U);
            ImGui::Text("Mission time %.2f s", live != nullptr ? live->time() : 0.0);
            ImGui::Text("Selected %zu", selection.indices().size());
            ImGui::Text("Pending commands %zu", live != nullptr
                ? live->command_center().pending_count() : 0U);
            draw_global_controls(live, replay);
            draw_target_picker(live, selection);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("SWARM")) {
            draw_target_picker(live, selection);
            draw_swarm_commands(live, selection, active_target());
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("DRONES")) {
            ImGui::Text("Selection %zu", selection.indices().size());
            draw_groups(live, selection);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("MISSION")) {
            draw_history(live);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("TELEMETRY")) {
            ImGui::TextDisabled("Telemetry aggregation arrives in R10.");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("EVENTS")) {
            ImGui::TextDisabled("Event stream and recording arrive in R10.");
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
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
