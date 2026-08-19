#pragma once

#include "render/gl/gpu_timer.hpp"
#include "render/gcs_panel.hpp"

#include <cstdint>
#include <cstddef>
#include <array>
#include <optional>
#include <string_view>

namespace drone::render {

class Profiler;
class ReplaySource;
class LiveSource;
class Renderer;
class Camera;
class Window;
class SelectionState;
struct HudLayout;

class Hud {
public:
    Hud(Window& window, Profiler& profiler, SelectionState& selection,
        bool gcs_visible = false, int gcs_section = 0);
    ~Hud();
    Hud(const Hud&) = delete;
    Hud& operator=(const Hud&) = delete;

    // `source` may be null. A non-empty error is rendered prominently while
    // leaving the empty scene and controls responsive.
    void draw(const Profiler& profiler, ReplaySource* source,
              LiveSource* live_source, Renderer& renderer, Camera& camera,
              std::string_view error,
              std::uint64_t frame_index);

private:
    void draw_editor(Renderer& renderer, Camera& camera, const HudLayout& layout);

    GpuTimer ui_gpu_timer_;
    GcsPanel gcs_panel_;
    SelectionState& selection_;
    bool follow_selected_ = false;
    bool performance_visible_ = true;
    bool help_visible_ = false;
    bool gcs_visible_ = false;
    bool gcs_layout_changed_ = false;
    float content_scale_ = 1.0F;
    std::array<char, 32> drone_filter_{};
    std::array<char, 48> save_as_id_{};
    std::array<char, 96> save_as_name_{};
    int palette_subtype_ = 0;
    int palette_variant_ = 0;
    int palette_type_ = 1;
    int gizmo_operation_ = 0;
    bool placement_armed_ = false;
    static constexpr std::size_t stage_count_ =
        static_cast<std::size_t>(Stage::count_);
    std::array<double, stage_count_> timing_cpu_mean_{};
    std::array<double, stage_count_> timing_cpu_p99_{};
    std::array<double, stage_count_> timing_gpu_mean_{};
    std::array<double, stage_count_> timing_gpu_p99_{};
    double next_timing_refresh_seconds_ = 0.0;
};

}  // namespace drone::render
