#include "render/environment/pack.hpp"
#include "render/environment/loader.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <chrono>
#include <set>
#include <thread>

namespace {
std::filesystem::path environments() {
    return std::filesystem::path(DRONE_ASSET_DIR) / "environments";
}
}

TEST_CASE("all shipped R4 environment packs load", "[r4][environment]") {
    const auto paths = drone::render::discover_environment_packs(environments());
    REQUIRE(paths.size() >= 3);
    std::set<std::string> names;
    for (const auto& path : paths) {
        const auto pack = drone::render::load_environment_pack(path);
        REQUIRE(pack.id == path.filename().string());
        REQUIRE(pack.version == 1);
        REQUIRE(names.insert(pack.name).second);
        REQUIRE_FALSE(pack.obstacles.subtypes.empty());
        REQUIRE(pack.spawn.default_altitude > 0.0F);
    }
}

TEST_CASE("default pack preserves the calibrated world", "[r4][environment]") {
    const auto pack = drone::render::load_environment_pack(environments() / "default");
    REQUIRE(pack.name == "Default Village");
    REQUIRE(pack.terrain.world_size == Catch::Approx(400.0F));
    REQUIRE(pack.terrain.heightmap == "terrain/heightmap.png");
    REQUIRE(pack.obstacles.subtypes.at("tree").variant_overrides[1].scale ==
            Catch::Approx(1.95F));
    REQUIRE(pack.obstacle_placements.size() == 36);
    REQUIRE(pack.obstacle_placements.front().stable_id == "obs-1");
    REQUIRE(pack.obstacle_placements.front().subtype == "house");
    REQUIRE(pack.obstacle_placements.back().stable_id == "obs-36");
}

TEST_CASE("pack parser rejects duplicate ids and traversal", "[r4][environment]") {
    constexpr auto invalid = R"({
      "name":"x","version":1,
      "terrain":{"worldSize":1,"maxHeight":0,"segments":1,"heightmap":"a","albedo":"b"},
      "sky":{"hdr":"c"},
      "lighting":{"sunColor":[1,1,1],"sunIntensity":1,"ambientColor":[1,1,1],"ambientIntensity":0.1,"fogDensity":0,"fogColor":[0,0,0]},
      "obstacles":{"subtypes":{"tree":{"folder":"tree","variants":1}}},
      "spawn":{"min":[-1,-1],"max":[1,1],"defaultAltitude":1},
      "obstacle_placements":[
        {"id":"same","subtype":"tree","variant":0,"type":"sphere","pos":[0,0,1],"radius":1},
        {"id":"same","subtype":"tree","variant":0,"type":"sphere","pos":[0,0,1],"radius":1}
      ]
    })";
    REQUIRE_THROWS_AS(
        drone::render::parse_environment_pack(invalid, environments() / "x"),
        std::invalid_argument);

    drone::render::EnvironmentPack pack;
    pack.directory = environments() / "default";
    REQUIRE_THROWS_AS(
        drone::render::resolve_environment_asset(pack, "../../outside"),
        std::invalid_argument);
}

TEST_CASE("environment loading completes off-thread", "[r4][environment]") {
    drone::render::EnvironmentLoader loader;
    REQUIRE(loader.request(environments() / "dusk"));
    std::optional<drone::render::EnvironmentPack> ready;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!ready.has_value() && std::chrono::steady_clock::now() < deadline) {
        ready = loader.poll();
        std::this_thread::yield();
    }
    REQUIRE(ready.has_value());
    REQUIRE(ready->id == "dusk");
    REQUIRE(ready->obstacle_placements.size() == 12);
}
