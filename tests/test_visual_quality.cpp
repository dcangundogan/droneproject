#include "render/visual_quality.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("R7 texture mip chains cover every downsample level", "[r7][texture]") {
    REQUIRE(drone::render::mip_level_count(1, 1) == 1);
    REQUIRE(drone::render::mip_level_count(256, 128) == 9);
    REQUIRE(drone::render::mip_level_count(300, 100) == 9);
    REQUIRE(drone::render::mip_level_count(0, 0) == 1);
}

TEST_CASE("R7 billboard footprint remains readable and bounded", "[r7][lod]") {
    REQUIRE(drone::render::stable_billboard_size(1.0F) == 9.0F);
    REQUIRE(drone::render::stable_billboard_size(100.0F) ==
            Catch::Approx(3.0F));
    REQUIRE(drone::render::stable_billboard_size(10000.0F) == 3.0F);
}
