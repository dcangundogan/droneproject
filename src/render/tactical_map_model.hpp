#pragma once

#include "render/replay/source.hpp"

#include <cstddef>
#include <span>

#include <glm/vec2.hpp>

namespace drone::render {

struct TacticalMapPosition {
    float x = 0.0F;
    float y = 0.0F;
};

class TacticalMapView {
public:
    void reset(float world_size) noexcept;
    void pan(float delta_pixels_x, float delta_pixels_y,
             float pixel_width, float pixel_height) noexcept;
    void zoom(float wheel_ticks, glm::vec2 anchor_pixels,
              glm::vec2 canvas_pixels) noexcept;

    [[nodiscard]] glm::vec2 world_to_screen(
        glm::vec2 world, glm::vec2 canvas_pixels) const noexcept;
    [[nodiscard]] glm::vec2 screen_to_world(
        glm::vec2 screen, glm::vec2 canvas_pixels) const noexcept;
    [[nodiscard]] glm::vec2 center() const noexcept { return center_; }
    [[nodiscard]] float visible_width() const noexcept { return visible_width_; }

private:
    glm::vec2 center_{0.0F, 0.0F};
    float base_world_size_ = 400.0F;
    float visible_width_ = 400.0F;
};

// Packs borrowed frame positions into caller-owned storage. The hot path does
// not allocate and never retains the source pointers.
[[nodiscard]] std::size_t pack_tactical_map_positions(
    const FrameView& frame, std::span<TacticalMapPosition> output) noexcept;

}  // namespace drone::render
