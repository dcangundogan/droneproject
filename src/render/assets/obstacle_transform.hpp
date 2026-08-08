#pragma once

#include "render/assets/manifests.hpp"
#include "sim/obstacles.hpp"

#include <cstddef>

#include <glm/vec3.hpp>

namespace drone::render {

struct ObstaclePlacement {
    glm::vec3 position{};
    float yaw_radians = 0.0F;
    glm::vec3 scale{1.0F};
};

// Uses the simulation's explicit variant when valid, then the retired viewer's
// per-subtype round-robin fallback. Returns -1 when variant_count is not positive.
[[nodiscard]] int resolve_variant(
    const Obstacle& obstacle,
    int variant_count,
    std::size_t instance_index
) noexcept;

// Full placement composition ported from
// viewer/src/scene/Obstacles.tsx:154-172 and :236-257.
[[nodiscard]] ObstaclePlacement place_obstacle(
    const Obstacle& obstacle,
    float subtype_scale,
    ObstacleSizing sizing,
    const VariantOverride& override_
) noexcept;

}  // namespace drone::render
