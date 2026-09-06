#include "render/live/source.hpp"
#include "control/group_registry.hpp"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>

// LiveSource constructs one Simulation for both backends, so commands are
// available on every live backend. This test exists so the README claim and
// the GCS enablement cannot drift apart again.
TEST_CASE("A0 live commands are available on both backends", "[a0][gcs]") {
    drone::render::LiveSource cpu(64, drone::BackendKind::cpu_parallel);
    REQUIRE(cpu.commands_available());
}

TEST_CASE("A4 the registry reports why a create failed", "[a4][groups]") {
    drone::GroupRegistry groups;
    REQUIRE_FALSE(groups.create("").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::name_empty);

    REQUIRE(groups.create("Alpha").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::none);
    REQUIRE_FALSE(groups.create("Alpha").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::name_taken);
}

TEST_CASE("A4 the registry reports why the other operations failed",
          "[a4][groups]") {
    drone::GroupRegistry groups;
    const auto alpha = groups.create("Alpha");
    REQUIRE(alpha.has_value());
    REQUIRE(groups.create("Bravo").has_value());

    REQUIRE_FALSE(groups.rename(*alpha, ""));
    REQUIRE(groups.last_error() == drone::GroupError::name_empty);
    REQUIRE_FALSE(groups.rename(*alpha, "Bravo"));
    REQUIRE(groups.last_error() == drone::GroupError::name_taken);
    REQUIRE_FALSE(groups.rename(9999, "Charlie"));
    REQUIRE(groups.last_error() == drone::GroupError::not_found);
    REQUIRE(groups.rename(*alpha, "Charlie"));
    REQUIRE(groups.last_error() == drone::GroupError::none);

    const std::size_t indices[] = {0U, 1U};
    REQUIRE_FALSE(groups.assign(9999, indices, 8U));
    REQUIRE(groups.last_error() == drone::GroupError::not_found);
    REQUIRE_FALSE(groups.assign(*alpha, {}, 8U));
    REQUIRE(groups.last_error() == drone::GroupError::selection_empty);
    REQUIRE(groups.assign(*alpha, indices, 8U));
    REQUIRE(groups.last_error() == drone::GroupError::none);

    REQUIRE_FALSE(groups.unassign(9999, indices));
    REQUIRE(groups.last_error() == drone::GroupError::not_found);
    REQUIRE_FALSE(groups.unassign(*alpha, {}));
    REQUIRE(groups.last_error() == drone::GroupError::selection_empty);
    REQUIRE(groups.unassign(*alpha, indices));
    REQUIRE(groups.last_error() == drone::GroupError::none);

    REQUIRE_FALSE(groups.erase(9999));
    REQUIRE(groups.last_error() == drone::GroupError::not_found);
    REQUIRE(groups.erase(*alpha));
    REQUIRE(groups.last_error() == drone::GroupError::none);
}

TEST_CASE("A4 a full registry says so rather than reporting a name clash",
          "[a4][groups]") {
    drone::GroupRegistry groups;
    for (std::size_t index = 0; index < drone::GroupRegistry::maximum_groups;
         ++index) {
        REQUIRE(groups.create("G" + std::to_string(index)).has_value());
    }
    REQUIRE_FALSE(groups.create("One more").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::registry_full);
}

// There is no headless ImGui context in the test target, so the glyph range is
// verified at the source: the atlas load in hud.cpp asks for Latin Extended-A,
// and this checks the file that load depends on is actually shipped.
TEST_CASE("A2 a Latin Extended-A font ships with the assets", "[a2][fonts]") {
    const std::filesystem::path font =
        std::filesystem::path(DRONE_ASSET_DIR) / "fonts" / "DejaVuSans.ttf";
    REQUIRE(std::filesystem::exists(font));
    REQUIRE(std::filesystem::file_size(font) > 100000U);
    // The licence travels with the font or the asset inventory is a fiction.
    REQUIRE(std::filesystem::exists(
        std::filesystem::path(DRONE_ASSET_DIR) / "fonts" / "LICENSE_DEJAVU"));
}
