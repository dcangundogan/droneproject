#pragma once

#include "sim/obstacles.hpp"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <glm/mat4x4.hpp>

namespace drone::render {

class Sky;

class ObstacleRenderer {
public:
    explicit ObstacleRenderer(const std::filesystem::path& asset_dir);
    ~ObstacleRenderer();
    ObstacleRenderer(const ObstacleRenderer&) = delete;
    ObstacleRenderer& operator=(const ObstacleRenderer&) = delete;

    // Rebuilds static instance batches. Call only when the obstacle set changes.
    void set_obstacles(const std::vector<Obstacle>& obstacles);
    void draw(const glm::mat4& view, const glm::mat4& projection,
              const Sky& sky, bool realistic) const;
    [[nodiscard]] std::size_t fallback_count() const noexcept;
    [[nodiscard]] const std::vector<std::string>& warnings() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
