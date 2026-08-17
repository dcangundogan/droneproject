#include "render/hud_layout.hpp"

namespace drone::render {

HudLayout compute_hud_layout(float viewport_width, float viewport_height,
                             float content_scale, bool gcs_visible) noexcept {
    const float width = std::max(viewport_width, 1.0F);
    const float height = std::max(viewport_height, 1.0F);
    const float scale = std::clamp(content_scale, 1.0F, 2.0F);
    const float margin = std::min(10.0F * scale, width * 0.02F);
    const float gap = std::max(4.0F, 8.0F * scale);

    const float right_width = std::clamp(330.0F * scale, 220.0F,
                                         width * 0.30F);
    const float left_width = std::clamp(360.0F * scale, 0.0F,
                                        width * 0.30F);
    const float center_x = margin + left_width;
    const float right_x = width - margin - right_width;
    const float center_width = std::max(
        1.0F, right_x - gap - center_x);

    const float render_height = std::clamp(
        185.0F * scale, 100.0F, height * 0.27F);
    const float drones_height = std::clamp(
        260.0F * scale, 120.0F, height * 0.36F);
    const float detail_y = margin + render_height + gap + drones_height + gap;
    const float detail_height = std::max(
        1.0F, height - margin - detail_y);

    const float performance_height = std::clamp(
        225.0F * scale, 130.0F, height * 0.34F);
    const float replay_height = std::clamp(
        105.0F * scale, 70.0F, height * 0.17F);
    const float replay_y = height - margin - replay_height;
    const float help_y = margin + performance_height + gap;
    const float help_height = std::max(
        1.0F, replay_y - gap - help_y);

    HudLayout layout;
    const float left_content_width = std::max(1.0F, left_width - gap);
    if (gcs_visible) {
        const float available = std::max(2.0F, height - 2.0F * margin - gap);
        const float gcs_height = std::clamp(
            available * 0.68F, std::min(300.0F * scale, available * 0.75F),
            available * 0.75F);
        layout.gcs = {margin, margin, left_content_width, gcs_height};
        layout.editor = {
            margin, margin + gcs_height + gap, left_content_width,
            std::max(1.0F, available - gcs_height)};
    } else {
        layout.gcs = {margin, margin, left_content_width, 1.0F};
        layout.editor = {
            margin, margin, left_content_width,
            std::max(1.0F, height - 2.0F * margin)};
    }
    layout.performance = {center_x, margin, center_width, performance_height};
    layout.help = {center_x, help_y, center_width, help_height};
    layout.render_settings = {right_x, margin, right_width, render_height};
    layout.drones = {
        right_x, margin + render_height + gap, right_width, drones_height};
    layout.drone_detail = {right_x, detail_y, right_width, detail_height};
    layout.replay_controls = {
        center_x, replay_y, center_width, replay_height};
    return layout;
}

}  // namespace drone::render
