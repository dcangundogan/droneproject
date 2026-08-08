#include "render/instance_data.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("status colors match the browser viewer", "[r0][instances]") {
    // viewer/src/scene/Drones.tsx: armed 0x00ff88, crashed 0xff4d4d, else white.
    REQUIRE(drone::render::status_color(true, false) == 0xFF88FF00u);
    REQUIRE(drone::render::status_color(false, true) == 0xFF4D4DFFu);
    REQUIRE(drone::render::status_color(false, false) == 0xFFFFFFFFu);
    // A crashed drone reads as crashed even if still flagged armed.
    REQUIRE(drone::render::status_color(true, true) == 0xFF4D4DFFu);
}

TEST_CASE("instance layout stays 20 bytes", "[r0][instances]") {
    REQUIRE(sizeof(drone::render::Instance) == 20);
}
