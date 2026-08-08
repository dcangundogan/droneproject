#include "render/drone_mesh.hpp"
#include "render/assets/manifests.hpp"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>

namespace {
std::filesystem::path asset(const char* relative) {
    return std::filesystem::path(DRONE_ASSET_DIR) / relative;
}
}

TEST_CASE("R2 merges the real drone into one body geometry per LOD", "[r2][drone-mesh]") {
    const auto manifest = drone::render::parse_drone_manifest(
        drone::render::read_text_file(asset("drones/manifest.json")));
    const auto& entry = manifest.models.at(manifest.active);
    const auto rotor_names = drone::render::parse_rotor_indices(
        drone::render::read_text_file(asset(("drones/" + entry.rotor_indices).c_str())));
    const auto model = drone::render::load_model(
        asset(("drones/" + entry.gltf).c_str()), rotor_names, {});

    const auto l0 = drone::render::build_drone_body(model, entry.scale);
    const auto l1 = drone::render::build_drone_body(model, entry.scale, 4);
    REQUIRE_FALSE(l0.vertices.empty());
    REQUIRE_FALSE(l0.indices.empty());
    REQUIRE(l1.indices.size() < l0.indices.size());
    REQUIRE(l1.indices.size() % 3 == 0);
    for (const auto index : l1.indices) REQUIRE(index < l1.vertices.size());
}

TEST_CASE("R2 rotor merge bakes offsets and alternating spin", "[r2][drone-mesh]") {
    const auto rotor_names = std::vector<std::string>{
        "default012", "default013", "default014", "default015"};
    const auto model = drone::render::load_model(
        asset("drones/quadcopter.glb"), rotor_names, {});
    const auto rotors = drone::render::build_drone_rotors(model, 0.003F);

    REQUIRE_FALSE(rotors.vertices.empty());
    REQUIRE_FALSE(rotors.indices.empty());
    bool positive = false;
    bool negative = false;
    for (const auto& vertex : rotors.vertices) {
        positive = positive || vertex.spin_direction > 0.0F;
        negative = negative || vertex.spin_direction < 0.0F;
    }
    REQUIRE(positive);
    REQUIRE(negative);
}
