#include "render/coords.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;

TEST_CASE("the Three remap is its own inverse", "[r0][coords]") {
    const glm::vec3 world{1.0F, 2.0F, 3.0F};
    const glm::vec3 three = drone::render::three_from_world(world);
    // Sim (x, y, z_up) -> Three (x, z, y): viewer/src/data/coords.ts:11
    REQUIRE(three.x == 1.0F);
    REQUIRE(three.y == 3.0F);
    REQUIRE(three.z == 2.0F);
    const glm::vec3 back = drone::render::world_from_three(three);
    REQUIRE(back == world);
}

TEST_CASE("the glTF basis lifts model Y to world Z", "[r0][coords]") {
    const glm::mat4 basis = drone::render::gltf_basis();
    // A GLB's up axis (+Y) must become world up (+Z).
    const glm::vec4 up = basis * glm::vec4(0.0F, 1.0F, 0.0F, 0.0F);
    REQUIRE(up.x == Approx(0.0F).margin(1e-6));
    REQUIRE(up.y == Approx(0.0F).margin(1e-6));
    REQUIRE(up.z == Approx(1.0F).margin(1e-6));
    // A GLB's forward axis (-Z) must become world +Y, keeping the basis
    // right-handed so yaw is counter-clockwise seen from above.
    const glm::vec4 forward = basis * glm::vec4(0.0F, 0.0F, -1.0F, 0.0F);
    REQUIRE(forward.y == Approx(1.0F).margin(1e-6));
    // Rigid, no scale, no reflection.
    REQUIRE(glm::determinant(glm::mat3(basis)) == Approx(1.0F).margin(1e-6));
}
