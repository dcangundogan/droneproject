#include "render/assets/manifests.hpp"
#include "render/environment/pack.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <stdexcept>

using Catch::Approx;

namespace {
std::filesystem::path asset(const char* relative) {
    return std::filesystem::path(DRONE_ASSET_DIR) / relative;
}
}  // namespace

TEST_CASE("the real obstacle manifest parses with all overrides", "[r1][manifests]") {
    const auto manifest = drone::render::load_environment_pack(
        asset("environments/default")).obstacles;
    REQUIRE(manifest.subtypes.size() == 2);

    const auto& tree = manifest.subtypes.at("tree");
    REQUIRE(tree.folder == "obstacles/tree");
    REQUIRE(tree.scale == Approx(1.0F));
    REQUIRE(tree.variants == 3);
    REQUIRE(tree.sizing == drone::render::ObstacleSizing::intrinsic);
    REQUIRE(tree.variant_overrides.size() == 3);
    // Hand-tuned in the browser inspector; losing these means redoing the
    // calibration by hand. Offsets are THREE-space (y-up).
    REQUIRE(tree.variant_overrides[0].scale == Approx(1.08F));
    REQUIRE(tree.variant_overrides[0].offset[1] == Approx(-4.0F));
    REQUIRE(tree.variant_overrides[1].scale == Approx(1.95F));
    REQUIRE(tree.variant_overrides[1].offset[1] == Approx(-5.9F));
    REQUIRE(tree.variant_overrides[2].scale == Approx(1.52F));
    REQUIRE(tree.variant_overrides[2].offset[1] == Approx(-6.95F));

    const auto& house = manifest.subtypes.at("house");
    REQUIRE(house.variants == 2);
    REQUIRE(house.variant_overrides[0].scale == Approx(0.96F));
    REQUIRE(house.variant_overrides[1].scale == Approx(1.78F));
    REQUIRE(house.variant_overrides[1].offset[0] == Approx(-1.3F));
    REQUIRE(house.variant_overrides[1].offset[1] == Approx(0.35F));
    REQUIRE(house.variant_overrides[1].offset[2] == Approx(-0.25F));
    REQUIRE(house.variant_overrides[1].yaw_deg == Approx(0.0F));
}

TEST_CASE("the real terrain manifest parses", "[r1][manifests]") {
    const auto manifest = drone::render::load_environment_pack(
        asset("environments/default")).terrain;
    REQUIRE(manifest.world_size == Approx(400.0F));
    REQUIRE(manifest.max_height == Approx(2.0F));
    REQUIRE(manifest.segments == 128);
    REQUIRE(manifest.heightmap == "terrain/heightmap.png");
    REQUIRE(manifest.albedo == "terrain/grass.jpg");
    REQUIRE(manifest.albedo_repeat == Approx(90.0F));
}

TEST_CASE("the real drone manifest and rotor indices parse", "[r1][manifests]") {
    const auto manifest = drone::render::parse_drone_manifest(
        drone::render::read_text_file(asset("drones/manifest.json"))
    );
    REQUIRE(manifest.active == "quadcopter");
    const auto& model = manifest.models.at("quadcopter");
    REQUIRE(model.gltf == "quadcopter.glb");
    REQUIRE(model.scale == Approx(0.003F));

    const auto rotors = drone::render::parse_rotor_indices(
        drone::render::read_text_file(asset("drones/quadcopter/rotor_indices.json"))
    );
    REQUIRE(rotors.size() == 4);
    REQUIRE(rotors[0] == "default012");
    REQUIRE(rotors[3] == "default015");
}

TEST_CASE("missing variantOverrides are padded to identity", "[r1][manifests]") {
    const auto manifest = drone::render::parse_obstacle_manifest(R"({
        "subtypes": { "rock": { "folder": "rock", "scale": 2.0, "variants": 3 } }
    })");
    const auto& rock = manifest.subtypes.at("rock");
    REQUIRE(rock.variant_overrides.size() == 3);
    for (const auto& override : rock.variant_overrides) {
        REQUIRE(override.scale == Approx(1.0F));
        REQUIRE(override.offset[0] == Approx(0.0F));
        REQUIRE(override.yaw_deg == Approx(0.0F));
    }
    REQUIRE(rock.sizing == drone::render::ObstacleSizing::intrinsic);
    REQUIRE(rock.extension == "gltf");
}

TEST_CASE("sizing modes parse and unknown ones are rejected", "[r1][manifests]") {
    const auto wire = drone::render::parse_obstacle_manifest(
        R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"wire"}}})"
    );
    REQUIRE(wire.subtypes.at("a").sizing == drone::render::ObstacleSizing::wire);
    const auto fit = drone::render::parse_obstacle_manifest(
        R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"fit"}}})"
    );
    REQUIRE(fit.subtypes.at("a").sizing == drone::render::ObstacleSizing::fit);
    REQUIRE_THROWS_AS(
        drone::render::parse_obstacle_manifest(
            R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"blob"}}})"
        ),
        std::invalid_argument
    );
}

TEST_CASE("malformed manifests throw rather than silently defaulting", "[r1][manifests]") {
    REQUIRE_THROWS_AS(
        drone::render::parse_obstacle_manifest("not json"), std::invalid_argument
    );
    REQUIRE_THROWS_AS(drone::render::parse_obstacle_manifest("{}"), std::invalid_argument);
    REQUIRE_THROWS_AS(
        drone::render::parse_terrain_manifest(
            R"({"worldSize":0,"maxHeight":2,"segments":128})"
        ),
        std::invalid_argument
    );
    REQUIRE_THROWS_AS(
        drone::render::parse_obstacle_manifest(
            R"({"subtypes":{"a":{"folder":"a","variants":0}}})"
        ),
        std::invalid_argument
    );
    REQUIRE_THROWS_AS(
        drone::render::read_text_file("nope/nope.json"), std::runtime_error
    );
}
