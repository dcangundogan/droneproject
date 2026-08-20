#pragma once

#include <string_view>

namespace drone::render {

enum class QualityPreset { low, medium, high, ultra };

struct QualitySettings {
    int msaa_samples = 2;
    int shadow_kernel_radius = 1;
    float anisotropy = 8.0F;
    float fog_density = 0.0F;
    float ambient_boost = 1.0F;
    int art_level = 0;
};

[[nodiscard]] constexpr QualitySettings quality_settings(
    QualityPreset preset) noexcept {
    switch (preset) {
    case QualityPreset::low:
        // R7's production path: 2x MSAA, 8x anisotropy, 3x3 PCF, and no
        // R11 shader treatment. This mapping is an acceptance contract.
        return {2, 1, 8.0F, 0.0F, 1.0F, 0};
    case QualityPreset::medium:
        return {2, 1, 8.0F, 0.0015F, 1.08F, 1};
    case QualityPreset::high:
        return {4, 1, 12.0F, 0.0030F, 1.15F, 2};
    case QualityPreset::ultra:
        return {8, 2, 16.0F, 0.0045F, 1.20F, 3};
    }
    return {};
}

[[nodiscard]] const char* quality_preset_name(QualityPreset preset) noexcept;
[[nodiscard]] bool parse_quality_preset(
    std::string_view text, QualityPreset& preset) noexcept;

[[nodiscard]] int mip_level_count(int width, int height) noexcept;
[[nodiscard]] float stable_billboard_size(float view_depth) noexcept;

}  // namespace drone::render
