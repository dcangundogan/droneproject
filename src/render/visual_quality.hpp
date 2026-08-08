#pragma once

namespace drone::render {

[[nodiscard]] int mip_level_count(int width, int height) noexcept;
[[nodiscard]] float stable_billboard_size(float view_depth) noexcept;

}  // namespace drone::render
