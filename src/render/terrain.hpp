#pragma once

#include "render/visual_quality.hpp"

#include "render/assets/manifests.hpp"
#include "render/environment/pack.hpp"

#include <filesystem>
#include <memory>

#include <glm/mat4x4.hpp>

namespace drone::render {

class Terrain {
public:
    // Missing or unreadable height/albedo assets select the debug-grid path.
    Terrain(const std::filesystem::path& asset_dir,
            const TerrainManifest& manifest);
    ~Terrain();
    Terrain(const Terrain&) = delete;
    Terrain& operator=(const Terrain&) = delete;

    void draw(const glm::mat4& view, const glm::mat4& projection,
              bool realistic, unsigned int shadow_texture,
              const glm::mat4& light_view_projection,
              bool shadows_enabled, const SkyManifest& sky,
              const LightingManifest& lighting) const;
    [[nodiscard]] bool using_fallback() const noexcept;
    [[nodiscard]] float height_at(float x, float y) const noexcept;
    void set_albedo_repeat(float repeat) noexcept;
    void set_quality(QualityPreset quality) noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
