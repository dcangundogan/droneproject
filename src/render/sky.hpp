#pragma once

#include "render/visual_quality.hpp"

#include <array>
#include <filesystem>
#include <memory>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

namespace drone::render {

class Sky {
public:
    // Missing or unreadable HDR data selects the debug background.
    explicit Sky(const std::filesystem::path& hdr_path, float exposure = 1.0F);
    ~Sky();
    Sky(const Sky&) = delete;
    Sky& operator=(const Sky&) = delete;

    void draw_background(const glm::mat4& view,
                         const glm::mat4& projection,
                         QualityPreset quality = QualityPreset::low,
                         const std::array<float, 3>& fog_color = {
                             0.031F, 0.031F, 0.063F}) const;
    [[nodiscard]] const std::array<glm::vec3, 9>& irradiance() const noexcept;
    [[nodiscard]] float intensity() const noexcept;
    void set_exposure(float exposure) noexcept;
    void advance(float delta_seconds) noexcept;
    [[nodiscard]] bool using_fallback() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
