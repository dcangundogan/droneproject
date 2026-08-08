#include "render/assets/heightmap.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <stdexcept>

using Catch::Approx;

TEST_CASE("a flat heightmap encodes to the neutral normal", "[r1][heightmap]") {
    drone::render::Heightmap flat;
    flat.width = 8;
    flat.height = 8;
    flat.red.assign(64, 128);
    const auto normals = drone::render::derive_normal_map(flat, 2.0F, 400.0F);
    REQUIRE(normals.size() == 64 * 4);
    for (std::size_t index = 0; index < normals.size(); index += 4) {
        REQUIRE(normals[index] == 128);
        REQUIRE(normals[index + 1] == 128);
        REQUIRE(normals[index + 2] == 255);
        REQUIRE(normals[index + 3] == 255);
    }
}

TEST_CASE("a west-to-east ramp tilts the normal in X", "[r1][heightmap]") {
    drone::render::Heightmap ramp;
    ramp.width = 16;
    ramp.height = 4;
    ramp.red.resize(64);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 16; ++x) {
            ramp.red[static_cast<std::size_t>(y) * 16 +
                     static_cast<std::size_t>(x)] =
                static_cast<unsigned char>(x * 16);
        }
    }
    const auto normals = drone::render::derive_normal_map(ramp, 10.0F, 16.0F);
    const std::size_t middle = (1 * 16 + 8) * 4;
    REQUIRE(normals[middle] < 128);
    REQUIRE(normals[middle + 1] == 128);
    REQUIRE(normals[middle + 2] > 128);
}

TEST_CASE("border sampling clamps rather than wrapping", "[r1][heightmap]") {
    drone::render::Heightmap step;
    step.width = 4;
    step.height = 1;
    step.red = {0, 0, 255, 255};
    const auto normals = drone::render::derive_normal_map(step, 5.0F, 4.0F);
    REQUIRE(normals.size() == 16);
    for (std::size_t index = 0; index < normals.size(); index += 4) {
        REQUIRE(normals[index + 3] == 255);
    }
    REQUIRE(normals[0] == 128);
}

TEST_CASE("the real heightmap decodes", "[r1][heightmap]") {
    const auto map = drone::render::load_heightmap(
        std::filesystem::path(DRONE_ASSET_DIR) /
            "environments/default/terrain/heightmap.png");
    REQUIRE(map.width > 0);
    REQUIRE(map.height > 0);
    REQUIRE(map.red.size() ==
            static_cast<std::size_t>(map.width) *
                static_cast<std::size_t>(map.height));
    const auto normals = drone::render::derive_normal_map(map, 2.0F, 400.0F);
    REQUIRE(normals.size() == map.red.size() * 4);
}

TEST_CASE("height sampling spans zero to max_height", "[r1][heightmap]") {
    drone::render::Heightmap map;
    map.width = 2;
    map.height = 1;
    map.red = {0, 255};
    REQUIRE(drone::render::sample_height(map, 0.0F, 0.0F, 2.0F) == Approx(0.0F));
    REQUIRE(drone::render::sample_height(map, 1.0F, 0.0F, 2.0F) == Approx(2.0F));
    REQUIRE(drone::render::sample_height(map, -5.0F, 9.0F, 2.0F) == Approx(0.0F));
}

TEST_CASE("a missing image throws", "[r1][heightmap]") {
    REQUIRE_THROWS_AS(drone::render::load_heightmap("nope.png"),
                      std::runtime_error);
}
