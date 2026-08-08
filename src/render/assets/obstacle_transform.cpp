#include "render/assets/obstacle_transform.hpp"

#include "render/coords.hpp"

#include <glm/trigonometric.hpp>

namespace drone::render {

int resolve_variant(
    const Obstacle& obstacle,
    int variant_count,
    std::size_t instance_index
) noexcept {
    if (variant_count <= 0) return -1;
    if (obstacle.variant >= 0 && obstacle.variant < variant_count) {
        return obstacle.variant;
    }
    return static_cast<int>(instance_index % static_cast<std::size_t>(variant_count));
}

ObstaclePlacement place_obstacle(
    const Obstacle& obstacle,
    float subtype_scale,
    ObstacleSizing sizing,
    const VariantOverride& override_
) noexcept {
    // viewer/src/scene/Obstacles.tsx:161-165 grounds box models because the
    // simulation position is their collision centre while their GLB origin is
    // at the base. Other primitive positions are already the intended anchor.
    const float ground_z = obstacle.center.z -
        (obstacle.type == ObstacleType::box ? obstacle.extents.z : 0.0F);

    // variantOverrides are authored in the retired viewer's Three.js y-up
    // space (Obstacles.tsx:166); keep the axis conversion centralized.
    const glm::vec3 world_offset = world_from_three(glm::vec3{
        override_.offset[0], override_.offset[1], override_.offset[2]
    });

    ObstaclePlacement placement;
    placement.position = {
        obstacle.center.x + world_offset.x,
        obstacle.center.y + world_offset.y,
        ground_z + world_offset.z,
    };
    // Three.js rotates these y-up assets about Y; after the glTF basis change,
    // that is a rotation about world Z (Obstacles.tsx:168-169).
    placement.yaw_radians = glm::radians(override_.yaw_deg) +
        obstacle.model_yaw_radians;

    // viewer/src/scene/Obstacles.tsx:236-257. "fit" is reserved and currently
    // shares intrinsic sizing; wire sizing reproduces the collision primitive.
    glm::vec3 base_scale{subtype_scale};
    if (sizing == ObstacleSizing::wire) {
        switch (obstacle.type) {
            case ObstacleType::box:
                base_scale = {
                    obstacle.extents.x * 2.0F,
                    obstacle.extents.y * 2.0F,
                    obstacle.extents.z * 2.0F,
                };
                break;
            case ObstacleType::cylinder:
                base_scale = {
                    obstacle.radius * 2.0F,
                    obstacle.radius * 2.0F,
                    obstacle.half_height * 2.0F,
                };
                break;
            case ObstacleType::sphere:
                base_scale = glm::vec3{obstacle.radius * 2.0F};
                break;
        }
    }
    placement.scale = base_scale * override_.scale * obstacle.model_scale;
    return placement;
}

}  // namespace drone::render
