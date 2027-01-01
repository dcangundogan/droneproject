#include "sim/simulation.hpp"
#include "render/environment/pack.hpp"
#include "support/golden_trace.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace {

void apply_formation(drone::Simulation& simulation, const std::string& scenario) {
    if (scenario == "formation_grid") simulation.formation_grid();
    else if (scenario == "formation_circle") simulation.formation_circle();
    else if (scenario == "formation_v") simulation.formation_v();
    else if (scenario == "formation_column") simulation.formation_column();
    else if (scenario == "formation_arrow") simulation.formation_arrow();
    else if (scenario == "formation_helix") simulation.formation_helix();
    else if (scenario == "formation_rings") simulation.formation_rings();
}

void check_formation_trace(const std::string& scenario) {
    const auto trace = drone::test::GoldenTrace::load(
        std::filesystem::path(DRONE_TEST_DATA_DIR) /
        (scenario + "_n25_seed42.json")
    );
    drone::Simulation simulation(25);
    simulation.use_legacy_linear_motor_command();
    simulation.set_obstacles(drone::render::load_environment_pack(
        std::filesystem::path(DRONE_ASSET_DIR) / "environments/default"
    ).obstacle_placements);
    simulation.reset();
    simulation.takeoff(8.0F);
    double squared_position_error = 0.0;
    std::size_t samples = 0;
    bool discrete_matches = true;
    const std::size_t action_tick = trace.tick_count() / 4U;
    for (std::size_t tick = 0; tick < trace.tick_count(); ++tick) {
        if (scenario == "formation_transition") {
            if (tick == action_tick) simulation.formation_grid();
            else if (tick == trace.tick_count() / 2U) simulation.formation_circle();
        } else if (scenario == "waypoint_obstacles" && tick == action_tick) {
            simulation.set_waypoint(35.0F, 35.0F, 8.0F);
        } else if (tick == action_tick) {
            apply_formation(simulation, scenario);
        }
        simulation.step();
        const auto& state = simulation.state();
        for (std::size_t i = 0; i < trace.drone_count(); ++i) {
            const auto expected = trace.drone(tick, i);
            const double dx = static_cast<double>(state.x[i]) - expected[0];
            const double dy = static_cast<double>(state.y[i]) - expected[1];
            const double dz = static_cast<double>(state.z[i]) - expected[2];
            squared_position_error += dx * dx + dy * dy + dz * dz;
            ++samples;
            discrete_matches = discrete_matches &&
                static_cast<float>(state.armed[i]) == expected[11] &&
                static_cast<float>(state.crashed[i]) == expected[12];
        }
    }
    const double rms = std::sqrt(squared_position_error / samples);
    std::cout << scenario << " position RMS error: " << rms << " m\n";
    INFO("position RMS error: " << rms << " m");
    REQUIRE(rms <= 0.05);
    REQUIRE(discrete_matches);
}

void check_crash_trace() {
    const auto trace = drone::test::GoldenTrace::load(
        std::filesystem::path(DRONE_TEST_DATA_DIR) /
        "crash_cascade_n25_seed42.json"
    );
    drone::Simulation simulation(25);
    simulation.use_legacy_linear_motor_command();
    simulation.set_obstacles({});
    auto& state = simulation.mutable_state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.x[i] = static_cast<float>(i) * 10.0F;
        state.y[i] = 0.0F;
        state.z[i] = 5.0F;
        state.target_x[i] = state.x[i];
        state.target_y[i] = 0.0F;
        state.target_z[i] = 5.0F;
        state.armed[i] = 1U;
    }
    for (std::size_t tick = 0; tick < trace.tick_count(); ++tick) {
        if (tick == trace.tick_count() / 4U) {
            state.x[0] = 0.0F;
            state.x[1] = 0.1F;
        } else if (tick == trace.tick_count() / 2U) {
            state.x[2] = 0.2F;
        }
        simulation.step();
        for (std::size_t i = 0; i < trace.drone_count(); ++i) {
            const auto expected = trace.drone(tick, i);
            REQUIRE(static_cast<float>(state.crashed[i]) == expected[12]);
        }
    }
}

}  // namespace

TEST_CASE("formation trajectories match the Python oracle", "[formation][parity][phase3]") {
    SECTION("grid") { check_formation_trace("formation_grid"); }
    SECTION("circle") { check_formation_trace("formation_circle"); }
    SECTION("V") { check_formation_trace("formation_v"); }
    SECTION("column") { check_formation_trace("formation_column"); }
    SECTION("arrow") { check_formation_trace("formation_arrow"); }
    SECTION("helix") { check_formation_trace("formation_helix"); }
    SECTION("rings") { check_formation_trace("formation_rings"); }
    SECTION("transition") { check_formation_trace("formation_transition"); }
    SECTION("obstacle waypoint") { check_formation_trace("waypoint_obstacles"); }
}

TEST_CASE("crash cascade discrete trace matches Python", "[crash][parity][phase3]") {
    check_crash_trace();
}
