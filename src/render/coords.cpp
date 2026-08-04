#include "render/coords.hpp"

namespace drone::render {

glm::mat4 gltf_basis() noexcept {
    // Column-major. Maps model (x, y, z) -> world (x, -z, y):
    //   +Y (glTF up)      -> +Z (world up)
    //   -Z (glTF forward) -> +Y (world forward)
    // Determinant +1, so handedness and therefore yaw direction are preserved.
    glm::mat4 basis(1.0F);
    basis[1] = glm::vec4(0.0F, 0.0F, 1.0F, 0.0F);
    basis[2] = glm::vec4(0.0F, -1.0F, 0.0F, 0.0F);
    return basis;
}

}  // namespace drone::render
