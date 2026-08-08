#include "render/visual_quality.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>

namespace drone::render {

int mip_level_count(int width, int height) noexcept {
    const auto extent = static_cast<std::uint32_t>(
        std::max({width, height, 1}));
    return static_cast<int>(std::bit_width(extent));
}

float stable_billboard_size(float view_depth) noexcept {
    return std::clamp(260.0F / std::max(view_depth, 1.0F), 3.0F, 9.0F);
}

}  // namespace drone::render
