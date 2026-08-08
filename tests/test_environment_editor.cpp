#include "render/environment/editor.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace {

struct TemporaryTree {
    std::filesystem::path path;
    TemporaryTree() {
        path = std::filesystem::temp_directory_path() /
            ("drone-r5-" + std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(path);
    }
    ~TemporaryTree() {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

void touch(const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream(path, std::ios::binary).put('\0');
}

drone::render::EnvironmentPack test_pack(const std::filesystem::path& directory) {
    drone::render::EnvironmentPack pack;
    pack.id = "base";
    pack.name = "R5 Base";
    pack.directory = directory;
    pack.terrain.world_size = 200.0F;
    pack.terrain.max_height = 4.0F;
    pack.terrain.segments = 32;
    pack.terrain.heightmap = "terrain/height.png";
    pack.terrain.albedo = "terrain/albedo.png";
    pack.sky.hdr = "sky/sky.hdr";
    drone::render::ObstacleSubtypeEntry tree;
    tree.folder = "obstacles/tree";
    tree.variants = 2;
    tree.extension = "glb";
    pack.obstacles.subtypes.emplace("tree", tree);
    pack.spawn.minimum = {-20.0F, -20.0F};
    pack.spawn.maximum = {20.0F, 20.0F};
    pack.spawn.default_altitude = 8.0F;
    return pack;
}

}  // namespace

TEST_CASE("R5 editor retains fifty atomic undo operations", "[r5][editor]") {
    auto pack = test_pack(std::filesystem::path("virtual") / "base");
    drone::render::EnvironmentEditor editor(std::move(pack));
    for (int index = 0; index < 55; ++index) {
        static_cast<void>(editor.add(
            "tree", index % 2, drone::ObstacleType::cylinder,
            {static_cast<float>(index * 10), 0.0F, 2.0F}));
    }
    REQUIRE(editor.pack().obstacle_placements.size() == 55);
    int undos = 0;
    while (editor.undo()) ++undos;
    REQUIRE(undos == 50);
    REQUIRE(editor.pack().obstacle_placements.size() == 5);
    REQUIRE(editor.redo());
    REQUIRE(editor.pack().obstacle_placements.size() == 6);
}

TEST_CASE("R5 save-as reloads visual and hitbox edits identically",
          "[r5][editor][acceptance]") {
    TemporaryTree temporary;
    const auto source = temporary.path / "base";
    touch(source / "terrain/height.png");
    touch(source / "terrain/albedo.png");
    touch(source / "sky/sky.hdr");
    touch(source / "obstacles/tree/variant-0.glb");
    touch(source / "obstacles/tree/variant-1.glb");

    drone::render::EnvironmentEditor editor(test_pack(source));
    const auto index = editor.add(
        "tree", 1, drone::ObstacleType::box, {10.0F, 20.0F, 3.0F});
    editor.select(index);
    drone::Obstacle edited = *editor.selected();
    edited.center = {20.0F, -10.0F, 9.0F};
    edited.extents = {3.0F, 4.0F, 5.0F};
    edited.model_yaw_radians = 0.75F;
    edited.model_scale = 1.6F;
    REQUIRE(editor.update_selected(edited));
    REQUIRE(editor.set_terrain(320.0F, 7.5F, 96));

    const auto saved = editor.save_as("edited", "Edited R5 Pack");
    const auto reloaded = drone::render::load_environment_pack(
        temporary.path / "edited");
    REQUIRE(saved.name == "Edited R5 Pack");
    REQUIRE(reloaded.terrain.world_size == Catch::Approx(320.0F));
    REQUIRE(reloaded.terrain.max_height == Catch::Approx(7.5F));
    REQUIRE(reloaded.terrain.segments == 96);
    REQUIRE(reloaded.obstacle_placements.size() == 1);
    const auto& obstacle = reloaded.obstacle_placements.front();
    REQUIRE(obstacle.stable_id == "editor-1");
    REQUIRE(obstacle.center.x == Catch::Approx(20.0F));
    REQUIRE(obstacle.center.y == Catch::Approx(-10.0F));
    REQUIRE(obstacle.center.z == Catch::Approx(9.0F));
    REQUIRE(obstacle.extents.x == Catch::Approx(3.0F));
    REQUIRE(obstacle.extents.y == Catch::Approx(4.0F));
    REQUIRE(obstacle.extents.z == Catch::Approx(5.0F));
    REQUIRE(obstacle.model_yaw_radians == Catch::Approx(0.75F));
    REQUIRE(obstacle.model_scale == Catch::Approx(1.6F));
    REQUIRE(std::filesystem::equivalent(
        drone::render::resolve_environment_asset(reloaded, reloaded.sky.hdr),
        source / "sky/sky.hdr"));
}

TEST_CASE("R5 placed obstacle immediately deflects the running simulation",
          "[r5][editor][acceptance]") {
    drone::Simulation edited_simulation(1);
    drone::Simulation baseline(1);
    auto prepare = [](drone::Simulation& simulation) {
        simulation.set_obstacles({});
        simulation.reset();
        auto& state = simulation.mutable_state();
        state.x[0] = -35.0F;
        state.y[0] = 0.0F;
        state.z[0] = 8.0F;
        state.target_x[0] = state.x[0];
        state.target_y[0] = state.y[0];
        state.target_z[0] = state.z[0];
        state.armed[0] = 1U;
        simulation.set_waypoint(35.0F, 0.0F, 8.0F);
    };
    prepare(edited_simulation);
    prepare(baseline);

    auto pack = test_pack(std::filesystem::path("virtual") / "base");
    drone::render::EnvironmentEditor editor(
        std::move(pack), [&](const drone::render::EnvironmentPack& current,
                             drone::render::EditorChange change) {
            if (change != drone::render::EditorChange::terrain) {
                edited_simulation.set_obstacles(current.obstacle_placements);
            }
        });

    for (int tick = 0; tick < 50; ++tick) {
        edited_simulation.step();
        baseline.step();
    }
    const auto generation_before = edited_simulation.obstacle_generation();
    static_cast<void>(editor.add(
        "tree", 0, drone::ObstacleType::cylinder, {-20.0F, 0.0F, 0.0F}));
    REQUIRE(edited_simulation.obstacle_generation() == generation_before + 1);

    float maximum_lateral_difference = 0.0F;
    for (int tick = 0; tick < 300; ++tick) {
        edited_simulation.step();
        baseline.step();
        maximum_lateral_difference = std::max(
            maximum_lateral_difference,
            std::abs(edited_simulation.state().y[0] - baseline.state().y[0]));
    }
    REQUIRE(maximum_lateral_difference > 0.5F);
    REQUIRE(edited_simulation.state().crashed[0] == 0U);
}
