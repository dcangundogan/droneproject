#include "render/tactical_map_model.hpp"

#include <algorithm>
#include <cmath>

namespace drone::render {

namespace {
glm::vec2 safe_canvas(glm::vec2 canvas) noexcept {
    return {std::max(canvas.x, 1.0F), std::max(canvas.y, 1.0F)};
}
}

void TacticalMapView::reset(float world_size) noexcept {
    base_world_size_ = std::max(world_size, 1.0F);
    visible_width_ = base_world_size_;
    center_ = {};
}

glm::vec2 TacticalMapView::world_to_screen(
    glm::vec2 world, glm::vec2 canvas_pixels) const noexcept {
    const glm::vec2 canvas = safe_canvas(canvas_pixels);
    const float visible_height = visible_width_ * canvas.y / canvas.x;
    return {
        canvas.x * (0.5F + (world.x - center_.x) / visible_width_),
        canvas.y * (0.5F - (world.y - center_.y) / visible_height)};
}

glm::vec2 TacticalMapView::screen_to_world(
    glm::vec2 screen, glm::vec2 canvas_pixels) const noexcept {
    const glm::vec2 canvas = safe_canvas(canvas_pixels);
    const float visible_height = visible_width_ * canvas.y / canvas.x;
    return {
        center_.x + (screen.x / canvas.x - 0.5F) * visible_width_,
        center_.y + (0.5F - screen.y / canvas.y) * visible_height};
}

void TacticalMapView::pan(
    float delta_pixels_x, float delta_pixels_y,
    float pixel_width, float pixel_height) noexcept {
    const glm::vec2 canvas = safe_canvas({pixel_width, pixel_height});
    const float visible_height = visible_width_ * canvas.y / canvas.x;
    center_.x -= delta_pixels_x / canvas.x * visible_width_;
    center_.y += delta_pixels_y / canvas.y * visible_height;
}

void TacticalMapView::zoom(
    float wheel_ticks, glm::vec2 anchor_pixels,
    glm::vec2 canvas_pixels) noexcept {
    if (wheel_ticks == 0.0F) return;
    const glm::vec2 before = screen_to_world(anchor_pixels, canvas_pixels);
    const float factor = std::pow(0.85F, wheel_ticks);
    visible_width_ = std::clamp(
        visible_width_ * factor, base_world_size_ * 0.02F,
        base_world_size_ * 8.0F);
    const glm::vec2 after = screen_to_world(anchor_pixels, canvas_pixels);
    center_ += before - after;
}

std::size_t pack_tactical_map_positions(
    const FrameView& frame, std::span<TacticalMapPosition> output) noexcept {
    if (frame.x == nullptr || frame.y == nullptr) return 0;
    const std::size_t count = std::min(frame.count, output.size());
    for (std::size_t index = 0; index < count; ++index) {
        output[index] = {frame.x[index], frame.y[index]};
    }
    return count;
}

}  // namespace drone::render
