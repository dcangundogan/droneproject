#pragma once

#include <algorithm>

namespace drone::render {

struct HudRect {
    float x = 0.0F;
    float y = 0.0F;
    float width = 0.0F;
    float height = 0.0F;
};

struct HudLayout {
    HudRect gcs;
    HudRect performance;
    HudRect help;
    HudRect render_settings;
    HudRect drones;
    HudRect drone_detail;
    HudRect editor;
    HudRect replay_controls;
};

struct FramebufferPoint {
    int x = 0;
    int y = 0;
};

[[nodiscard]] HudLayout compute_hud_layout(
    float viewport_width, float viewport_height, float content_scale,
    bool gcs_visible = false) noexcept;

[[nodiscard]] inline FramebufferPoint framebuffer_mouse_position(
    float mouse_x, float mouse_y, float framebuffer_scale_x,
    float framebuffer_scale_y) noexcept {
    return {
        static_cast<int>(mouse_x * framebuffer_scale_x),
        static_cast<int>(mouse_y * framebuffer_scale_y)};
}

[[nodiscard]] inline bool hud_rects_overlap(
    const HudRect& a, const HudRect& b) noexcept {
    return a.x < b.x + b.width && a.x + a.width > b.x &&
           a.y < b.y + b.height && a.y + a.height > b.y;
}

[[nodiscard]] inline bool hud_rect_inside(
    const HudRect& rect, float width, float height) noexcept {
    return rect.x >= 0.0F && rect.y >= 0.0F &&
           rect.x + rect.width <= width + 0.01F &&
           rect.y + rect.height <= height + 0.01F;
}

}  // namespace drone::render
