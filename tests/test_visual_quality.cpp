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

TEST_CASE("R11 low quality is the exact R7 rendering contract",
          "[r11][quality]") {
    using drone::render::QualityPreset;
    const auto low = drone::render::quality_settings(QualityPreset::low);
    REQUIRE(low.msaa_samples == 2);
    REQUIRE(low.shadow_kernel_radius == 1);
    REQUIRE(low.anisotropy == 8.0F);
    REQUIRE(low.fog_density == 0.0F);
    REQUIRE(low.ambient_boost == 1.0F);
    REQUIRE(low.art_level == 0);
}

TEST_CASE("R11 quality presets scale art without changing their stable order",
          "[r11][quality]") {
    using drone::render::QualityPreset;
    const auto medium = drone::render::quality_settings(QualityPreset::medium);
    const auto high = drone::render::quality_settings(QualityPreset::high);
    const auto ultra = drone::render::quality_settings(QualityPreset::ultra);
    REQUIRE(medium.art_level == 1);
    REQUIRE(high.art_level == 2);
    REQUIRE(ultra.art_level == 3);
    REQUIRE(medium.fog_density < high.fog_density);
    REQUIRE(high.fog_density < ultra.fog_density);
    REQUIRE(high.msaa_samples == 4);
    REQUIRE(ultra.msaa_samples == 8);
    REQUIRE(ultra.shadow_kernel_radius == 2);

    QualityPreset parsed = QualityPreset::low;
    REQUIRE(drone::render::parse_quality_preset("high", parsed));
    REQUIRE(parsed == QualityPreset::high);
    REQUIRE_FALSE(drone::render::parse_quality_preset("cinematic", parsed));
    REQUIRE(std::string_view(drone::render::quality_preset_name(parsed)) == "High");
}
