#pragma once

#include <array>
#include <string>
#include <vector>

namespace drone {

struct Vec3 {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

enum class ObstacleType {
    sphere,
    cylinder,
    box,
};

struct Obstacle {
    ObstacleType type = ObstacleType::sphere;
    Vec3 center{};
    Vec3 extents{};
    float radius = 0.0F;
    float half_height = 0.0F;
    std::string stable_id;
    std::string subtype;
    int variant = -1;
    // Per-placement visual transform. Collision geometry deliberately remains
    // independent so the editor can reproduce the old ObstacleInspector.
    float model_yaw_radians = 0.0F;
    float model_scale = 1.0F;

    [[nodiscard]] static Obstacle sphere(Vec3 center, float radius) noexcept;
    [[nodiscard]] static Obstacle cylinder(
        Vec3 center, float radius, float height
    ) noexcept;
    [[nodiscard]] static Obstacle box(Vec3 center, Vec3 half_extents) noexcept;
};

struct SdfSample {
    float distance = 0.0F;
    Vec3 normal{};
};

[[nodiscard]] SdfSample sample_sdf(const Obstacle& obstacle, Vec3 point) noexcept;

// Applies the engine's canonical placement rules in one shared path. Pack
// loads and editor updates must use this before publishing a new generation.
void normalize_obstacles(std::vector<Obstacle>& obstacles) noexcept;

}  // namespace drone
