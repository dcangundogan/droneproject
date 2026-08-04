#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>

namespace drone {
namespace {

float sign_nonzero(float value) noexcept {
    return value < 0.0F ? -1.0F : 1.0F;
}

float grid_snap(float value) noexcept {
    return std::copysign(
        std::floor(std::abs(value) / 10.0F + 0.5F) * 10.0F,
        value
    );
}

}  // namespace

Obstacle Obstacle::sphere(Vec3 center, float radius) noexcept {
    Obstacle result;
    result.type = ObstacleType::sphere;
    result.center = center;
    result.radius = radius;
    return result;
}

Obstacle Obstacle::cylinder(Vec3 center, float radius, float height) noexcept {
    Obstacle result;
    result.type = ObstacleType::cylinder;
    result.center = center;
    result.radius = radius;
    result.half_height = 0.5F * height;
    return result;
}

Obstacle Obstacle::box(Vec3 center, Vec3 half_extents) noexcept {
    Obstacle result;
    result.type = ObstacleType::box;
    result.center = center;
    result.extents = half_extents;
    return result;
}

SdfSample sample_sdf(const Obstacle& obstacle, Vec3 point) noexcept {
    const float dx = point.x - obstacle.center.x;
    const float dy = point.y - obstacle.center.y;
    const float dz = point.z - obstacle.center.z;

    if (obstacle.type == ObstacleType::sphere) {
        const float magnitude = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float safe = std::max(magnitude, 1.0e-6F);
        return {magnitude - obstacle.radius, {dx / safe, dy / safe, dz / safe}};
    }

    if (obstacle.type == ObstacleType::cylinder) {
        const float radial = std::sqrt(dx * dx + dy * dy);
        const float sdf_xy = radial - obstacle.radius;
        const float sdf_z = std::abs(dz) - obstacle.half_height;
        const float outside_xy = std::max(sdf_xy, 0.0F);
        const float outside_z = std::max(sdf_z, 0.0F);
        const float outside = std::sqrt(
            outside_xy * outside_xy + outside_z * outside_z
        );
        const float distance = outside + std::min(std::max(sdf_xy, sdf_z), 0.0F);
        const float safe_radial = std::max(radial, 1.0e-6F);
        const float radial_x = dx / safe_radial;
        const float radial_y = dy / safe_radial;
        const float axial_sign = sign_nonzero(dz);
        if (outside > 0.0F) {
            const float safe_outside = std::max(outside, 1.0e-6F);
            return {
                distance,
                {
                    outside_xy / safe_outside * radial_x,
                    outside_xy / safe_outside * radial_y,
                    outside_z / safe_outside * axial_sign,
                },
            };
        }
        if (sdf_xy >= sdf_z) {
            return {distance, {radial_x, radial_y, 0.0F}};
        }
        return {distance, {0.0F, 0.0F, axial_sign}};
    }

    const float qx = std::abs(dx) - obstacle.extents.x;
    const float qy = std::abs(dy) - obstacle.extents.y;
    const float qz = std::abs(dz) - obstacle.extents.z;
    const float px = std::max(qx, 0.0F);
    const float py = std::max(qy, 0.0F);
    const float pz = std::max(qz, 0.0F);
    const float outside = std::sqrt(px * px + py * py + pz * pz);
    const float distance = outside + std::min(std::max({qx, qy, qz}), 0.0F);
    if (outside > 0.0F) {
        const float safe = std::max(outside, 1.0e-6F);
        return {
            distance,
            {
                px * sign_nonzero(dx) / safe,
                py * sign_nonzero(dy) / safe,
                pz * sign_nonzero(dz) / safe,
            },
        };
    }
    if (qx >= qy && qx >= qz) {
        return {distance, {sign_nonzero(dx), 0.0F, 0.0F}};
    }
    if (qy >= qz) {
        return {distance, {0.0F, sign_nonzero(dy), 0.0F}};
    }
    return {distance, {0.0F, 0.0F, sign_nonzero(dz)}};
}

void Simulation::set_obstacles(std::vector<Obstacle> obstacles) {
    for (auto& obstacle : obstacles) {
        if (obstacle.type == ObstacleType::cylinder) {
            obstacle.center.x = grid_snap(obstacle.center.x);
            obstacle.center.y = grid_snap(obstacle.center.y);
            obstacle.center.z = obstacle.half_height;
        } else if (obstacle.type == ObstacleType::box) {
            obstacle.center.x = grid_snap(obstacle.center.x);
            obstacle.center.y = grid_snap(obstacle.center.y);
            obstacle.center.z = obstacle.extents.z;
        }
    }
    obstacles_ = std::move(obstacles);
    controller_.set_obstacles(obstacles_);
}

void Simulation::use_default_obstacles() {
    std::vector<Obstacle> obstacles;
    obstacles.reserve(36);
    const auto house = [&obstacles](float x, float y, int variant) {
        const Vec3 dimensions = variant == 0
            ? Vec3{5.2F, 3.5F, 8.1F}
            : Vec3{4.8F, 5.0F, 10.4F};
        obstacles.push_back(Obstacle::box(
            {x, y, dimensions.z}, dimensions
        ));
        auto& obstacle = obstacles.back();
        obstacle.stable_id = "obs-" + std::to_string(obstacles.size());
        obstacle.subtype = "house";
        obstacle.variant = variant;
    };
    const auto tree = [&obstacles](float x, float y, int variant) {
        const float radii[] = {4.2F, 3.1F, 3.3F};
        const float heights[] = {9.0F, 9.5F, 8.5F};
        obstacles.push_back(Obstacle::cylinder(
            {x, y, heights[variant] * 0.5F}, radii[variant], heights[variant]
        ));
        auto& obstacle = obstacles.back();
        obstacle.stable_id = "obs-" + std::to_string(obstacles.size());
        obstacle.subtype = "tree";
        obstacle.variant = variant;
    };

    house(-42.0F, -14.0F, 1); house(-31.0F, -25.0F, 0);
    house(-35.0F, 7.0F, 1); house(-45.0F, 21.0F, 0);
    house(-31.0F, 35.0F, 1); house(17.0F, -28.0F, 0);
    house(35.0F, -11.0F, 1); house(39.0F, 20.0F, 0);
    house(28.0F, 31.0F, 1); house(-17.0F, 53.0F, 0);
    house(11.0F, 59.0F, 1); house(39.0F, 56.0F, 0);
    house(-21.0F, -53.0F, 1); house(14.0F, -59.0F, 0);
    house(45.0F, -53.0F, 1); house(-42.0F, -53.0F, 0);

    tree(-10.0F, 0.0F, 0); tree(0.0F, 10.0F, 1);
    tree(10.0F, 0.0F, 2); tree(5.0F, -10.0F, 0);
    tree(-5.0F, -25.0F, 2); tree(45.0F, -20.0F, 1);
    tree(42.0F, 0.0F, 2); tree(48.0F, 8.0F, 0);
    tree(-55.0F, 0.0F, 2); tree(-52.0F, 12.0F, 1);
    tree(-25.0F, 18.0F, 0); tree(-25.0F, -8.0F, 1);
    tree(-5.0F, 30.0F, 2); tree(15.0F, 28.0F, 0);
    tree(-15.0F, 30.0F, 1); tree(-12.0F, -32.0F, 2);
    tree(25.0F, 5.0F, 0); tree(0.0F, -45.0F, 1);
    tree(-20.0F, -18.0F, 2); tree(40.0F, 45.0F, 0);
    set_obstacles(std::move(obstacles));
}

bool Simulation::spawn_blocked(float x, float y) const noexcept {
    for (const auto& obstacle : obstacles_) {
        const float dx = x - obstacle.center.x;
        const float dy = y - obstacle.center.y;
        if (obstacle.type == ObstacleType::box) {
            if (std::abs(dx) <= obstacle.extents.x + 3.0F &&
                std::abs(dy) <= obstacle.extents.y + 3.0F) {
                return true;
            }
        } else {
            const float clearance = obstacle.radius + 3.0F;
            if (dx * dx + dy * dy <= clearance * clearance) {
                return true;
            }
        }
    }
    return false;
}

}  // namespace drone
