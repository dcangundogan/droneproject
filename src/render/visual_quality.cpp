#include "render/visual_quality.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>

namespace drone::render {

const char* quality_preset_name(QualityPreset preset) noexcept {
    switch (preset) {
    case QualityPreset::low: return "Low";
    case QualityPreset::medium: return "Medium";
    case QualityPreset::high: return "High";
    case QualityPreset::ultra: return "Ultra";
    }
    return "Low";
}

bool parse_quality_preset(
    std::string_view text, QualityPreset& preset) noexcept {
    if (text == "low") preset = QualityPreset::low;
    else if (text == "medium") preset = QualityPreset::medium;
    else if (text == "high") preset = QualityPreset::high;
    else if (text == "ultra") preset = QualityPreset::ultra;
    else return false;
    return true;
}

int mip_level_count(int width, int height) noexcept {
    const auto extent = static_cast<std::uint32_t>(
        std::max({width, height, 1}));
    return static_cast<int>(std::bit_width(extent));
}

float stable_billboard_size(float view_depth) noexcept {
    return std::clamp(260.0F / std::max(view_depth, 1.0F), 3.0F, 9.0F);
}

}  // namespace drone::render
