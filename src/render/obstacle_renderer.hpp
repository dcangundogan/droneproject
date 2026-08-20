#pragma once

#include "sim/obstacles.hpp"
#include "render/assets/manifests.hpp"
#include "render/environment/pack.hpp"
#include "render/visual_quality.hpp"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <glm/mat4x4.hpp>

namespace drone::render {

class Sky;

class ObstacleRenderer {
public:
    ObstacleRenderer(const std::filesystem::path& pack_dir,
                     const ObstacleManifest& manifest);
    ~ObstacleRenderer();
    ObstacleRenderer(const ObstacleRenderer&) = delete;
    ObstacleRenderer& operator=(const ObstacleRenderer&) = delete;

    // Rebuilds static instance batches. Call only when the obstacle set changes.
    void set_obstacles(const std::vector<Obstacle>& obstacles);
    void draw(const glm::mat4& view, const glm::mat4& projection,
              const Sky& sky, bool realistic, const SkyManifest& sky_manifest,
              const LightingManifest& lighting, QualityPreset quality) const;
    void draw_hitboxes(const glm::mat4& view,
                       const glm::mat4& projection) const;
    // Returns the original obstacle index encoded in an offscreen R32UI ID
    // attachment. No CPU mesh intersection is performed.
    [[nodiscard]] std::optional<std::size_t> pick(
        const glm::mat4& view, const glm::mat4& projection,
        int width, int height, int x, int y);
    void prepare_picking(int width, int height);
    [[nodiscard]] std::size_t fallback_count() const noexcept;
    [[nodiscard]] const std::vector<std::string>& warnings() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
