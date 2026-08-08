#include "render/hud.hpp"

#include "render/profiler.hpp"
#include "render/replay/source.hpp"
#include "render/live/source.hpp"
#include "render/renderer.hpp"
#include "render/environment/editor.hpp"
#include "render/camera.hpp"
#include "render/window.hpp"

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <ImGuizmo.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <charconv>
#include <limits>
#include <string>

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace drone::render {
namespace {

constexpr std::array<double, 5> replay_speeds{0.25, 0.5, 1.0, 2.0, 4.0};
constexpr const char* replay_speed_labels[] = {"0.25x", "0.5x", "1x", "2x", "4x"};

void draw_timing_table(const Profiler& profiler) {
    constexpr ImGuiTableFlags flags =
        ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg |
        ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("timings", 5, flags)) return;
    ImGui::TableSetupColumn("Stage");
    ImGui::TableSetupColumn("CPU mean");
    ImGui::TableSetupColumn("CPU p99");
    ImGui::TableSetupColumn("GPU mean");
    ImGui::TableSetupColumn("GPU p99");
    ImGui::TableHeadersRow();
    for (int i = 0; i < static_cast<int>(Stage::count_); ++i) {
        const auto stage = static_cast<Stage>(i);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(Profiler::stage_name(stage));
        ImGui::TableSetColumnIndex(1);
        ImGui::Text("%.3f", profiler.mean_cpu(stage));
        ImGui::TableSetColumnIndex(2);
        ImGui::Text("%.3f", profiler.p99_cpu(stage));
        ImGui::TableSetColumnIndex(3);
        ImGui::Text("%.3f", profiler.mean_gpu(stage));
        ImGui::TableSetColumnIndex(4);
        ImGui::Text("%.3f", profiler.p99_gpu(stage));
    }
    ImGui::EndTable();
}

void draw_replay_controls(ReplaySource* source) {
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    const ImVec2 position{viewport->WorkPos.x + 10.0F,
                          viewport->WorkPos.y + viewport->WorkSize.y - 10.0F};
    ImGui::SetNextWindowPos(position, ImGuiCond_Always, ImVec2(0.0F, 1.0F));
    ImGui::SetNextWindowBgAlpha(0.88F);
    constexpr ImGuiWindowFlags flags =
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoSavedSettings;
    if (!ImGui::Begin("Replay Controls", nullptr, flags)) {
        ImGui::End();
        return;
    }

    if (source == nullptr) {
        ImGui::TextDisabled("No replay loaded");
        ImGui::End();
        return;
    }

    const bool paused = source->paused();
    if (ImGui::Button(paused ? "Play" : "Pause")) source->set_paused(!paused);
    ImGui::SameLine();
    ImGui::Text("%.2f / %.2f s", source->position(), source->stats().duration);

    double position_seconds = source->position();
    const double minimum = 0.0;
    const double maximum = source->stats().duration;
    ImGui::SetNextItemWidth(320.0F);
    if (ImGui::SliderScalar("Time", ImGuiDataType_Double, &position_seconds,
                            &minimum, &maximum, "%.2f s")) {
        source->seek(position_seconds);
    }

    int speed_index = 0;
    double smallest_delta = replay_speeds.back();
    for (int i = 0; i < static_cast<int>(replay_speeds.size()); ++i) {
        const double delta = std::abs(source->speed() - replay_speeds[static_cast<std::size_t>(i)]);
        if (delta < smallest_delta) {
            speed_index = i;
            smallest_delta = delta;
        }
    }
    ImGui::SetNextItemWidth(100.0F);
    if (ImGui::Combo("Speed", &speed_index, replay_speed_labels,
                     static_cast<int>(replay_speeds.size()))) {
        source->set_speed(replay_speeds[static_cast<std::size_t>(speed_index)]);
    }
    ImGui::End();
}

void draw_render_settings(Renderer& renderer) {
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    const ImVec2 position{
        viewport->WorkPos.x + viewport->WorkSize.x - 10.0F,
        viewport->WorkPos.y + 10.0F};
    ImGui::SetNextWindowPos(position, ImGuiCond_Always, ImVec2(1.0F, 0.0F));
    ImGui::SetNextWindowBgAlpha(0.88F);
    constexpr ImGuiWindowFlags flags =
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoSavedSettings;
    if (ImGui::Begin("Render Settings", nullptr, flags)) {
        bool realistic = renderer.realistic();
        if (ImGui::Checkbox("Realistic materials", &realistic)) {
            renderer.set_realistic(realistic);
        }
        bool shadows = renderer.shadows_enabled();
        if (ImGui::Checkbox("Near-cascade shadows", &shadows)) {
            renderer.set_shadows_enabled(shadows);
        }
        ImGui::SeparatorText("Environment");
        const std::size_t active = renderer.active_environment_index();
        const auto active_name = renderer.environment_name(active);
        if (ImGui::BeginCombo(
                "Pack", active_name.empty() ? "none" : active_name.data())) {
            for (std::size_t index = 0; index < renderer.environment_count(); ++index) {
                const auto name = renderer.environment_name(index);
                const bool selected = index == active;
                if (ImGui::Selectable(name.data(), selected)) {
                    static_cast<void>(renderer.request_environment(index));
                }
                if (selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
        if (renderer.environment_loading()) {
            ImGui::TextDisabled("Loading on worker...");
        }
        if (!renderer.environment_error().empty()) {
            ImGui::TextColored(
                ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "%s",
                renderer.environment_error().c_str());
        }
        ImGui::Text("Obstacle generation %llu",
                    static_cast<unsigned long long>(renderer.obstacle_generation()));
        if (renderer.last_environment_swap_ms() > 0.0) {
            ImGui::Text("Last swap %.3f ms", renderer.last_environment_swap_ms());
        }
    }
    ImGui::End();
}

std::optional<std::size_t> parse_drone_filter(const std::array<char, 32>& text) {
    if (text[0] == '\0') return std::nullopt;
    std::size_t value = 0;
    const char* begin = text.data();
    const char* end = begin;
    while (*end >= '0' && *end <= '9') ++end;
    if (end == begin || *end != '\0') return std::nullopt;
    const auto result = std::from_chars(begin, end, value);
    return result.ec == std::errc{} ? std::optional<std::size_t>{value}
                                    : std::nullopt;
}

void draw_drone_panels(
    ReplaySource* replay, LiveSource* live, Camera& camera,
    std::optional<std::size_t>& selected, bool& follow,
    std::array<char, 32>& filter) {
    const FrameView frame = replay != nullptr
        ? replay->current() : (live != nullptr ? live->current() : FrameView{});
    if (selected.has_value() && *selected >= frame.count) selected.reset();

    ImGui::SetNextWindowSize(ImVec2(330.0F, 430.0F), ImGuiCond_FirstUseEver);
    // The list is available immediately but starts collapsed: formatting even
    // the clipped visible slice is editor/UI work and must not consume the
    // normal 10k render-path budget until the operator opens the panel.
    ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Drones")) {
        ImGui::InputTextWithHint("##drone-search", "Drone ID", filter.data(), filter.size());
        const auto exact = parse_drone_filter(filter);
        ImGui::BeginChild("drone-list", ImVec2(0.0F, 0.0F), ImGuiChildFlags_Borders);
        if (exact.has_value()) {
            if (*exact < frame.count) {
                const std::string label = "Drone " + std::to_string(*exact);
                if (ImGui::Selectable(label.c_str(), selected == exact)) selected = exact;
            } else {
                ImGui::TextDisabled("No matching drone");
            }
        } else if (filter[0] == '\0') {
            ImGuiListClipper clipper;
            clipper.Begin(static_cast<int>(std::min<std::size_t>(
                frame.count, static_cast<std::size_t>(std::numeric_limits<int>::max()))));
            while (clipper.Step()) {
                for (int id = clipper.DisplayStart; id < clipper.DisplayEnd; ++id) {
                    const std::string label = "Drone " + std::to_string(id);
                    if (ImGui::Selectable(
                            label.c_str(), selected == static_cast<std::size_t>(id))) {
                        selected = static_cast<std::size_t>(id);
                    }
                }
            }
        } else {
            ImGui::TextDisabled("Enter a numeric drone ID");
        }
        ImGui::EndChild();
    }
    ImGui::End();

    if (!selected.has_value()) return;
    std::optional<DroneTelemetry> telemetry;
    if (live != nullptr) {
        telemetry = live->drone(*selected);
    } else if (replay != nullptr && *selected < frame.count) {
        telemetry = DroneTelemetry{
            frame.x[*selected], frame.y[*selected], frame.z[*selected],
            0.0F, 0.0F, 0.0F, frame.yaw[*selected], 1.0F, 1.0F,
            frame.armed[*selected] != 0, frame.crashed[*selected] != 0};
    }
    if (!telemetry.has_value()) return;

    if (follow) camera.focus({telemetry->x, telemetry->y, telemetry->z});
    if (ImGui::Begin("Drone Detail")) {
        ImGui::Text("Drone %zu", *selected);
        ImGui::Checkbox("Camera follow", &follow);
        ImGui::Separator();
        ImGui::Text("Position  %.3f  %.3f  %.3f",
                    telemetry->x, telemetry->y, telemetry->z);
        ImGui::Text("Velocity  %.3f  %.3f  %.3f",
                    telemetry->vx, telemetry->vy, telemetry->vz);
        ImGui::Text("Yaw %.3f rad", telemetry->yaw);
        ImGui::Text("Battery %.1f%%   Health %.1f%%",
                    telemetry->battery * 100.0F, telemetry->health * 100.0F);
        ImGui::Text("%s%s", telemetry->armed ? "Armed" : "Disarmed",
                    telemetry->crashed ? " / Crashed" : "");
    }
    ImGui::End();
}

}  // namespace

void Hud::draw_editor(Renderer& renderer, Camera& camera) {
    EnvironmentEditor& editor = renderer.editor();
    const auto& pack = editor.pack();

    ImGui::SetNextWindowSize(ImVec2(390.0F, 620.0F), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Environment Editor")) {
        ImGui::Text("%s (%zu obstacles)", pack.name.c_str(),
                    pack.obstacle_placements.size());
        ImGui::BeginDisabled(!editor.can_undo());
        if (ImGui::Button("Undo")) editor.undo();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!editor.can_redo());
        if (ImGui::Button("Redo")) editor.redo();
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Save")) renderer.save_environment();

        ImGui::SetNextItemWidth(120.0F);
        ImGui::InputTextWithHint("##save-as-id", "new-pack-id",
                                 save_as_id_.data(), save_as_id_.size());
        ImGui::SameLine();
        ImGui::SetNextItemWidth(150.0F);
        ImGui::InputTextWithHint("##save-as-name", "Display name",
                                 save_as_name_.data(), save_as_name_.size());
        ImGui::SameLine();
        if (ImGui::Button("Save As")) {
            renderer.save_environment_as(save_as_id_.data(), save_as_name_.data());
        }
        if (!renderer.editor_message().empty()) {
            ImGui::TextWrapped("%s", renderer.editor_message().c_str());
        }

        ImGui::SeparatorText("Palette");
        palette_subtype_ = std::clamp(
            palette_subtype_, 0,
            std::max(0, static_cast<int>(pack.obstacles.subtypes.size()) - 1));
        auto subtype = pack.obstacles.subtypes.begin();
        std::advance(subtype, palette_subtype_);
        if (subtype != pack.obstacles.subtypes.end() &&
            ImGui::BeginCombo("Subtype", subtype->first.c_str())) {
            int index = 0;
            for (const auto& [name, entry] : pack.obstacles.subtypes) {
                static_cast<void>(entry);
                if (ImGui::Selectable(name.c_str(), index == palette_subtype_)) {
                    palette_subtype_ = index;
                    palette_variant_ = 0;
                }
                ++index;
            }
            ImGui::EndCombo();
            subtype = pack.obstacles.subtypes.begin();
            std::advance(subtype, palette_subtype_);
        }
        if (subtype != pack.obstacles.subtypes.end()) {
            palette_variant_ = std::clamp(
                palette_variant_, 0, std::max(0, subtype->second.variants - 1));
            ImGui::SliderInt("Variant", &palette_variant_, 0,
                             std::max(0, subtype->second.variants - 1));
        }
        constexpr const char* types[] = {"Sphere", "Cylinder", "Box"};
        ImGui::Combo("Collision shape", &palette_type_, types, 3);
        if (ImGui::Button(placement_armed_ ? "Click terrain..." : "Place on terrain")) {
            placement_armed_ = !placement_armed_;
        }
        ImGui::SameLine();
        bool show_hitboxes = renderer.hitboxes_visible();
        if (ImGui::Checkbox("Hitbox overlay", &show_hitboxes)) {
            renderer.set_hitboxes_visible(show_hitboxes);
        }

        ImGui::SeparatorText("Terrain");
        float world_size = pack.terrain.world_size;
        float max_height = pack.terrain.max_height;
        int segments = pack.terrain.segments;
        bool terrain_changed = ImGui::DragFloat(
            "World size", &world_size, 1.0F, 1.0F, 4000.0F, "%.0f m");
        terrain_changed = ImGui::DragFloat(
            "Max height", &max_height, 0.05F, 0.0F, 100.0F) || terrain_changed;
        terrain_changed = ImGui::SliderInt(
            "Segments", &segments, 1, 512) || terrain_changed;
        if (terrain_changed) editor.set_terrain(world_size, max_height, segments);

        ImGui::SeparatorText("Obstacle Inspector");
        if (const Obstacle* current = editor.selected()) {
            Obstacle obstacle = *current;
            ImGui::Text("%s / %s / variant %d", obstacle.stable_id.c_str(),
                        obstacle.subtype.c_str(), obstacle.variant);
            ImGui::RadioButton("Translate (W)", &gizmo_operation_, 0);
            ImGui::SameLine();
            ImGui::RadioButton("Rotate Z (E)", &gizmo_operation_, 1);
            ImGui::SameLine();
            ImGui::RadioButton("Scale (R)", &gizmo_operation_, 2);
            bool changed = ImGui::DragFloat3(
                "Position", &obstacle.center.x, 0.1F);
            changed = ImGui::DragFloat(
                "Model yaw", &obstacle.model_yaw_radians, 0.01F) || changed;
            changed = ImGui::DragFloat(
                "Model scale", &obstacle.model_scale, 0.01F, 0.01F, 100.0F) || changed;
            int type = static_cast<int>(obstacle.type);
            if (ImGui::Combo("Hitbox type", &type, types, 3)) {
                obstacle.type = static_cast<ObstacleType>(type);
                obstacle.radius = std::max(obstacle.radius, 2.5F);
                obstacle.half_height = std::max(obstacle.half_height, 3.0F);
                obstacle.extents.x = std::max(obstacle.extents.x, 2.5F);
                obstacle.extents.y = std::max(obstacle.extents.y, 2.5F);
                obstacle.extents.z = std::max(obstacle.extents.z, 2.5F);
                changed = true;
            }
            if (obstacle.type == ObstacleType::box) {
                changed = ImGui::DragFloat3(
                    "Half extents", &obstacle.extents.x, 0.1F, 0.01F, 100.0F) || changed;
            } else {
                changed = ImGui::DragFloat(
                    "Radius", &obstacle.radius, 0.1F, 0.01F, 100.0F) || changed;
                if (obstacle.type == ObstacleType::cylinder) {
                    float height = obstacle.half_height * 2.0F;
                    if (ImGui::DragFloat("Height", &height, 0.1F, 0.02F, 200.0F)) {
                        obstacle.half_height = height * 0.5F;
                        changed = true;
                    }
                }
            }
            if (changed) editor.update_selected(std::move(obstacle));
            if (ImGui::Button("Delete selected")) editor.erase_selected();
            ImGui::TextDisabled("Hold Shift while translating to snap to 10 m");
        } else {
            ImGui::TextDisabled("Click an obstacle to select it (GPU ID pass)");
        }
    }
    ImGui::End();

    if (ImGui::IsKeyPressed(ImGuiKey_W)) gizmo_operation_ = 0;
    if (ImGui::IsKeyPressed(ImGuiKey_E)) gizmo_operation_ = 1;
    if (ImGui::IsKeyPressed(ImGuiKey_R)) gizmo_operation_ = 2;

    if (const Obstacle* current = editor.selected()) {
        glm::mat4 matrix = glm::translate(glm::mat4(1.0F), glm::vec3{
            current->center.x, current->center.y, current->center.z});
        matrix = glm::rotate(matrix, current->model_yaw_radians,
                             glm::vec3{0.0F, 0.0F, 1.0F});
        matrix = glm::scale(matrix, glm::vec3(current->model_scale));
        ImGuizmo::SetOrthographic(false);
        ImGuizmo::SetDrawlist();
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGuizmo::SetRect(viewport->Pos.x, viewport->Pos.y,
                          viewport->Size.x, viewport->Size.y);
        const ImGuizmo::OPERATION operation = gizmo_operation_ == 0
            ? ImGuizmo::TRANSLATE : (gizmo_operation_ == 1
                ? ImGuizmo::ROTATE : ImGuizmo::SCALE);
        float snap[3]{10.0F, 10.0F, 10.0F};
        float* snapping = operation == ImGuizmo::TRANSLATE && ImGui::GetIO().KeyShift
            ? snap : nullptr;
        if (ImGuizmo::Manipulate(glm::value_ptr(camera.view()),
                glm::value_ptr(camera.projection()), operation,
                ImGuizmo::WORLD, glm::value_ptr(matrix), nullptr, snapping)) {
            float translation[3]{};
            float rotation[3]{};
            float scale[3]{};
            ImGuizmo::DecomposeMatrixToComponents(
                glm::value_ptr(matrix), translation, rotation, scale);
            Obstacle edited = *current;
            edited.center = {translation[0], translation[1], translation[2]};
            edited.model_yaw_radians = rotation[2] * 0.01745329251994329577F;
            edited.model_scale = std::max(
                (std::abs(scale[0]) + std::abs(scale[1]) + std::abs(scale[2])) / 3.0F,
                0.01F);
            editor.update_selected(std::move(edited));
        }
    }

    ImGuiIO& io = ImGui::GetIO();
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.WantCaptureMouse &&
        !ImGuizmo::IsOver() && !ImGuizmo::IsUsing()) {
        const int mouse_x = static_cast<int>(
            io.MousePos.x * io.DisplayFramebufferScale.x);
        const int mouse_y = static_cast<int>(
            io.MousePos.y * io.DisplayFramebufferScale.y);
        if (placement_armed_) {
            const float ndc_x = 2.0F * io.MousePos.x /
                std::max(io.DisplaySize.x, 1.0F) - 1.0F;
            const float ndc_y = 1.0F - 2.0F * io.MousePos.y /
                std::max(io.DisplaySize.y, 1.0F);
            const glm::mat4 inverse = glm::inverse(
                camera.projection() * camera.view());
            glm::vec4 near_point = inverse * glm::vec4(ndc_x, ndc_y, -1.0F, 1.0F);
            glm::vec4 far_point = inverse * glm::vec4(ndc_x, ndc_y, 1.0F, 1.0F);
            near_point /= near_point.w;
            far_point /= far_point.w;
            const glm::vec3 direction = glm::normalize(
                glm::vec3(far_point - near_point));
            if (std::abs(direction.z) > 1.0e-5F) {
                const float t = -near_point.z / direction.z;
                const glm::vec3 ground = glm::vec3(near_point) +
                    direction * std::max(t, 0.0F);
                auto selected_subtype = editor.pack().obstacles.subtypes.begin();
                std::advance(selected_subtype, palette_subtype_);
                if (selected_subtype != editor.pack().obstacles.subtypes.end()) {
                    const float height = renderer.terrain_height_at(ground.x, ground.y);
                    static_cast<void>(editor.add(
                        selected_subtype->first, palette_variant_,
                        static_cast<ObstacleType>(palette_type_),
                        {ground.x, ground.y, height}));
                }
            }
            placement_armed_ = false;
        } else {
            editor.select(renderer.pick_obstacle(camera, mouse_x, mouse_y));
        }
    }
}

Hud::Hud(Window& window, Profiler& profiler)
    : ui_gpu_timer_(profiler, Stage::ui) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    ImGui::StyleColorsDark();

    if (!ImGui_ImplGlfw_InitForOpenGL(window.handle(), true)) {
        ImGui::DestroyContext();
        throw std::runtime_error("could not initialize the ImGui GLFW backend");
    }
    if (!ImGui_ImplOpenGL3_Init("#version 450 core")) {
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        throw std::runtime_error("could not initialize the ImGui OpenGL backend");
    }
    if (!ImGui_ImplOpenGL3_CreateDeviceObjects()) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        throw std::runtime_error("could not create the ImGui OpenGL objects");
    }
}

Hud::~Hud() {
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}

void Hud::draw(const Profiler& profiler, ReplaySource* source,
               LiveSource* live_source, Renderer& renderer, Camera& camera,
               std::string_view error,
               std::uint64_t frame_index) {
    ScopedGpuTimer gpu_timer(ui_gpu_timer_);
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(
        ImVec2(viewport->WorkPos.x + 10.0F, viewport->WorkPos.y + 10.0F),
        ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.86F);
    constexpr ImGuiWindowFlags overlay_flags =
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDecoration |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_NoFocusOnAppearing;
    if (ImGui::Begin("Performance HUD", nullptr, overlay_flags)) {
        if (!error.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.35F, 0.35F, 1.0F));
            ImGui::TextWrapped("Replay error: %.*s", static_cast<int>(error.size()), error.data());
            ImGui::PopStyleColor();
            ImGui::Separator();
        }

        const double frame_ms = profiler.last_cpu(Stage::frame) +
                                profiler.last_cpu(Stage::present);
        ImGui::Text("FPS %.1f   Frame %.3f ms", ImGui::GetIO().Framerate, frame_ms);
        ImGui::Text("Frame %llu   Dropped %llu",
                    static_cast<unsigned long long>(frame_index),
                    static_cast<unsigned long long>(profiler.dropped()));
        if (live_source != nullptr) {
            ImGui::Text("Backend %.*s (live)",
                        static_cast<int>(live_source->backend_label().size()),
                        live_source->backend_label().data());
        } else {
            ImGui::TextUnformatted("Backend replay");
        }

        if (source != nullptr) {
            const FrameView frame = source->current();
            const auto& scenario = source->meta().scenario;
            ImGui::Text("Drones %zu   Mission %.2f s", frame.count, source->position());
            ImGui::Text("Scenario %s", scenario.has_value() ? scenario->c_str() : "none");
            if (source->stats().skipped_lines != 0) {
                ImGui::TextColored(ImVec4(1.0F, 0.75F, 0.2F, 1.0F),
                                   "Skipped replay lines: %zu",
                                   source->stats().skipped_lines);
            }
        } else if (live_source != nullptr) {
            ImGui::Text("Drones %zu   Mission %.2f s",
                        live_source->count(), live_source->time());
            ImGui::TextUnformatted("Scenario none");
        } else {
            ImGui::TextUnformatted("Drones 0   Mission 0.00 s");
            ImGui::TextUnformatted("Scenario none");
        }
        ImGui::SeparatorText("Timings (ms)");
        draw_timing_table(profiler);
    }
    ImGui::End();

    draw_replay_controls(source);
    draw_render_settings(renderer);
    draw_drone_panels(source, live_source, camera, selected_drone_,
                      follow_selected_, drone_filter_);
    draw_editor(renderer, camera);

    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}

}  // namespace drone::render
