#include "render/assets/obstacle_transform.hpp"

#include "render/assets/manifests.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>

using Catch::Approx;
using drone::render::ObstacleSizing;
using drone::render::VariantOverride;

TEST_CASE(
    "box obstacles are anchored to the ground, not their centre",
    "[r1][obstacle-transform]"
) {
    // The sim puts box pos.z at the collision centre; building GLBs put their
    // origin at the base, so the visual drops by half_extents.z before the
    // override offset is applied. Obstacles.tsx:161-165.
    auto box = drone::Obstacle::box({10.0F, -20.0F, 6.0F}, {3.0F, 4.0F, 6.0F});
    const VariantOverride identity{};
    const auto placed = drone::render::place_obstacle(
        box, 1.0F, ObstacleSizing::intrinsic, identity
    );
    REQUIRE(placed.position.x == Approx(10.0F));
    REQUIRE(placed.position.y == Approx(-20.0F));
    REQUIRE(placed.position.z == Approx(0.0F));
}

TEST_CASE("non-box obstacles keep their z", "[r1][obstacle-transform]") {
    auto cylinder = drone::Obstacle::cylinder({1.0F, 2.0F, 7.0F}, 2.0F, 10.0F);
    const auto placed = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::intrinsic, VariantOverride{}
    );
    REQUIRE(placed.position.z == Approx(7.0F));
}

TEST_CASE(
    "override offsets convert from THREE y-up to world z-up",
    "[r1][obstacle-transform]"
) {
    // Obstacles.tsx:166 applies offset[1] to THREE's Y (world up) and offset[2]
    // to THREE's Z (world Y). Copying the triple verbatim would be wrong.
    auto cylinder = drone::Obstacle::cylinder({0.0F, 0.0F, 0.0F}, 1.0F, 2.0F);
    VariantOverride override{};
    override.offset = {{1.0F, 2.0F, 3.0F}};
    const auto placed = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::intrinsic, override
    );
    REQUIRE(placed.position.x == Approx(1.0F));
    REQUIRE(placed.position.y == Approx(3.0F));
    REQUIRE(placed.position.z == Approx(2.0F));
}

TEST_CASE(
    "intrinsic and fit sizing both use the manifest scale",
    "[r1][obstacle-transform]"
) {
    // 'fit' is reserved and behaves as 'intrinsic' today: Obstacles.tsx:243.
    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 5.0F);
    VariantOverride override{};
    override.scale = 2.0F;
    for (const auto sizing : {ObstacleSizing::intrinsic, ObstacleSizing::fit}) {
        const auto placed = drone::render::place_obstacle(sphere, 1.5F, sizing, override);
        REQUIRE(placed.scale.x == Approx(3.0F));
        REQUIRE(placed.scale.y == Approx(3.0F));
        REQUIRE(placed.scale.z == Approx(3.0F));
    }
}

TEST_CASE(
    "wire sizing derives scale from the collision primitive",
    "[r1][obstacle-transform]"
) {
    // Obstacles.tsx:247-255, with the THREE (x, z, y) ordering undone.
    const VariantOverride identity{};

    auto box = drone::Obstacle::box({0.0F, 0.0F, 0.0F}, {3.0F, 4.0F, 5.0F});
    const auto boxed = drone::render::place_obstacle(
        box, 1.0F, ObstacleSizing::wire, identity
    );
    REQUIRE(boxed.scale.x == Approx(6.0F));
    REQUIRE(boxed.scale.y == Approx(8.0F));
    REQUIRE(boxed.scale.z == Approx(10.0F));

    auto cylinder = drone::Obstacle::cylinder({0.0F, 0.0F, 0.0F}, 2.0F, 9.0F);
    const auto cylindrical = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::wire, identity
    );
    REQUIRE(cylindrical.scale.x == Approx(4.0F));
    REQUIRE(cylindrical.scale.y == Approx(4.0F));
    REQUIRE(cylindrical.scale.z == Approx(9.0F));

    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 3.0F);
    const auto spherical = drone::render::place_obstacle(
        sphere, 1.0F, ObstacleSizing::wire, identity
    );
    REQUIRE(spherical.scale.x == Approx(6.0F));
    REQUIRE(spherical.scale.z == Approx(6.0F));
}

TEST_CASE("yawDeg becomes radians about world Z", "[r1][obstacle-transform]") {
    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 1.0F);
    VariantOverride override{};
    override.yaw_deg = 90.0F;
    const auto placed = drone::render::place_obstacle(
        sphere, 1.0F, ObstacleSizing::intrinsic, override
    );
    REQUIRE(placed.yaw_radians == Approx(1.57079633F).margin(1e-6));
}

TEST_CASE(
    "variant resolution honours the sim then falls back round-robin",
    "[r1][obstacle-transform]"
) {
    // Obstacles.tsx:99-105.
    auto obstacle = drone::Obstacle::sphere({0, 0, 0}, 1.0F);
    obstacle.variant = 2;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 0) == 2);

    obstacle.variant = -1;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 4) == 1);

    obstacle.variant = 7;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 4) == 1);

    obstacle.variant = 0;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 9) == 0);
    REQUIRE(drone::render::resolve_variant(obstacle, 0, 9) == -1);
}

TEST_CASE(
    "the real tree and house variants land where the viewer put them",
    "[r1][obstacle-transform]"
) {
    // R1's acceptance criterion in executable form. Values derived by applying
    // Obstacles.tsx's composition to the real manifest overrides.
    const auto manifest = drone::render::parse_obstacle_manifest(
        drone::render::read_text_file(
            std::filesystem::path(DRONE_ASSET_DIR) / "obstacles/manifest.json"
        )
    );

    const auto& tree = manifest.subtypes.at("tree");
    auto trunk = drone::Obstacle::cylinder({12.0F, -8.0F, 0.0F}, 1.5F, 14.0F);
    trunk.subtype = "tree";

    // variant 0: scale 1.08, offset [0, -4, 0] -> world z -4.
    auto placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[0]
    );
    REQUIRE(placed.position.x == Approx(12.0F));
    REQUIRE(placed.position.y == Approx(-8.0F));
    REQUIRE(placed.position.z == Approx(-4.0F));
    REQUIRE(placed.scale.x == Approx(1.08F));

    // variant 1: scale 1.95, offset [0, -5.9, 0].
    placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[1]
    );
    REQUIRE(placed.position.z == Approx(-5.9F));
    REQUIRE(placed.scale.x == Approx(1.95F));

    // variant 2: scale 1.52, offset [0, -6.95, 0].
    placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[2]
    );
    REQUIRE(placed.position.z == Approx(-6.95F));
    REQUIRE(placed.scale.x == Approx(1.52F));

    const auto& house = manifest.subtypes.at("house");
    auto building = drone::Obstacle::box({30.0F, 40.0F, 5.0F}, {6.0F, 8.0F, 5.0F});
    building.subtype = "house";

    // variant 0: scale 0.96, zero offset, ground-anchored to z = 0.
    placed = drone::render::place_obstacle(
        building, house.scale, house.sizing, house.variant_overrides[0]
    );
    REQUIRE(placed.position.x == Approx(30.0F));
    REQUIRE(placed.position.y == Approx(40.0F));
    REQUIRE(placed.position.z == Approx(0.0F));
    REQUIRE(placed.scale.x == Approx(0.96F));

    // variant 1: scale 1.78, offset [-1.3, 0.35, -0.25]
    //   -> world (x-1.3, y-0.25, z+0.35), z anchored from 5 - 5 = 0.
    placed = drone::render::place_obstacle(
        building, house.scale, house.sizing, house.variant_overrides[1]
    );
    REQUIRE(placed.position.x == Approx(28.7F));
    REQUIRE(placed.position.y == Approx(39.75F));
    REQUIRE(placed.position.z == Approx(0.35F));
    REQUIRE(placed.scale.x == Approx(1.78F));
}
