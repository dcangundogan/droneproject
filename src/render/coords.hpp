#pragma once

#include <glm/glm.hpp>

// Coordinate conventions for the native renderer. This is the ONLY place an
// axis mapping is written down; do not scatter swaps through the renderer.
//
// World space is z-up: (x, y, z_up), identical to the simulation's SwarmState,
// so simulation positions are used verbatim with no remap on the render path.
//
// For reference when reading the retired browser viewer: Three.js is y-up, so
// that viewer mapped sim (x, y, z) to three (x, z, y) in
// viewer/src/data/coords.ts:11. Values lifted from those sources -- notably the
// obstacle manifest's variantOverrides offsets and the light/camera positions --
// are expressed in THREE space and must be converted, not copied.
//
// glTF/GLB assets are y-up per the glTF 2.0 specification, so loaded geometry
// is rebased once at load time via gltf_basis().

namespace drone::render {

inline constexpr glm::vec3 world_up{0.0F, 0.0F, 1.0F};

// Model space (glTF, y-up) -> world space (z-up). A +90 degree rotation about
// X: +Y becomes +Z, -Z becomes +Y. Applied to merged geometry at load time,
// BEFORE any per-instance yaw, because yaw is about world Z.
[[nodiscard]] glm::mat4 gltf_basis() noexcept;

// Reference conversions for values quoted from the Three.js viewer.
[[nodiscard]] constexpr glm::vec3 three_from_world(glm::vec3 w) noexcept {
    return {w.x, w.z, w.y};
}
[[nodiscard]] constexpr glm::vec3 world_from_three(glm::vec3 t) noexcept {
    return {t.x, t.z, t.y};
}

}  // namespace drone::render
