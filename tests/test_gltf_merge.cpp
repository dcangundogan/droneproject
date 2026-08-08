#include "render/assets/gltf.hpp"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include <glm/geometric.hpp>

namespace {
std::filesystem::path asset(const char* relative) {
    return std::filesystem::path(DRONE_ASSET_DIR) / relative;
}
}  // namespace

TEST_CASE("a real obstacle GLB merges into per-material groups", "[r1][gltf]") {
    const auto model = drone::render::load_model(
        asset("environments/default/obstacles/tree/variant-0.glb"), {}, {});
    REQUIRE_FALSE(model.body.empty());
    for (const auto& group : model.body) {
        REQUIRE_FALSE(group.vertices.empty());
        REQUIRE(group.indices.size() % 3 == 0);
        for (const auto index : group.indices) {
            REQUIRE(index < group.vertices.size());
        }
    }
    REQUIRE(model.bbox_max.x > model.bbox_min.x);
    REQUIRE(model.bbox_max.z > model.bbox_min.z);
}

TEST_CASE("the mixed-extension tree variant loads as .gltf", "[r1][gltf]") {
    const auto folder = asset("environments/default/obstacles/tree");
    const auto resolved =
        drone::render::resolve_variant_path(folder, 1, 3, "glb");
    REQUIRE(resolved.has_value());
    REQUIRE(resolved->extension() == ".gltf");

    const auto zero = drone::render::resolve_variant_path(folder, 0, 3, "gltf");
    REQUIRE(zero.has_value());
    REQUIRE(zero->extension() == ".glb");

    const auto single =
        drone::render::resolve_variant_path(folder, 0, 1, "glb");
    REQUIRE_FALSE(single.has_value());

    const auto missing =
        drone::render::resolve_variant_path(folder, 9, 12, "glb");
    REQUIRE_FALSE(missing.has_value());
}

TEST_CASE("the house blocklist drops the fire-escape stairs", "[r1][gltf]") {
    const auto& blocked = drone::render::blocked_materials_for("house");
    REQUIRE(blocked.contains("Stairs"));
    REQUIRE(blocked.contains("Street lamp"));
    REQUIRE(blocked.contains("Ground"));
    REQUIRE(blocked.size() == 12);
    REQUIRE(drone::render::blocked_materials_for("tree").empty());

    const auto unfiltered = drone::render::load_model(
        asset("environments/default/obstacles/house/variant-0.glb"), {}, {});
    const auto filtered = drone::render::load_model(
        asset("environments/default/obstacles/house/variant-0.glb"), {}, blocked);

    std::size_t unfiltered_verts = 0;
    for (const auto& group : unfiltered.body) {
        unfiltered_verts += group.vertices.size();
    }
    std::size_t filtered_verts = 0;
    for (const auto& group : filtered.body) {
        filtered_verts += group.vertices.size();
    }

    REQUIRE(filtered_verts < unfiltered_verts);
    for (const auto& group : filtered.body) {
        REQUIRE_FALSE(blocked.contains(group.material_name));
    }
}

TEST_CASE("the drone GLB separates its four rotors", "[r1][gltf]") {
    const auto rotors = std::vector<std::string>{
        "default012", "default013", "default014", "default015"};
    const auto model =
        drone::render::load_model(asset("drones/quadcopter.glb"), rotors, {});
    REQUIRE(model.rotors.size() == 4);
    REQUIRE_FALSE(model.body.empty());
    for (const auto& rotor : model.rotors) {
        REQUIRE_FALSE(rotor.vertices.empty());
        glm::vec3 minimum = rotor.vertices.front().position;
        glm::vec3 maximum = minimum;
        for (const auto& vertex : rotor.vertices) {
            minimum = glm::min(minimum, vertex.position);
            maximum = glm::max(maximum, vertex.position);
        }
        // gltfWalker.ts:70-96 recentres on the bbox centre, not the arithmetic
        // vertex centroid (the asymmetric real prop differs by ~5.9 units).
        REQUIRE(glm::length((minimum + maximum) * 0.5F) < 0.001F);
    }
    const float spread = glm::length(
        model.rotors[0].local_position - model.rotors[1].local_position);
    REQUIRE(spread > 0.0F);
}

TEST_CASE("an unreadable model throws", "[r1][gltf]") {
    REQUIRE_THROWS_AS(drone::render::load_model("nope.glb", {}, {}),
                      std::runtime_error);
}
