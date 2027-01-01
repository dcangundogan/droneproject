#include "render/environment/pack.hpp"
#include "sim/simulation.hpp"
#include "support/golden_trace.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace {

void require_trace(const std::string& scenario, bool apply_formation) {
    const auto trace = drone::test::GoldenTrace::load(
        std::filesystem::path(DRONE_TEST_DATA_DIR) /
        (scenario + "_n25_seed42.json")
    );
    drone::Simulation simulation(25);
    simulation.use_legacy_linear_motor_command();
    if (apply_formation) {
        simulation.set_obstacles(drone::render::load_environment_pack(
            std::filesystem::path(DRONE_ASSET_DIR) / "environments/default"
        ).obstacle_placements);
    } else {
        simulation.set_obstacles({});
    }
    simulation.reset();
    simulation.takeoff(8.0F);

    double squared_position_error = 0.0;
    std::size_t samples = 0;
    bool discrete_matches = true;
    const std::size_t action_tick = trace.tick_count() / 4U;
    for (std::size_t tick = 0; tick < trace.tick_count(); ++tick) {
        if (apply_formation && tick == action_tick) simulation.formation_grid();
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
    INFO(scenario << " strict-reference position RMS: " << rms << " m");
    REQUIRE(rms <= 0.05);
    REQUIRE(discrete_matches);
}

}  // namespace

TEST_CASE("seed-42 strict reference builds and advances one control tick", "[p3][parity]") {
    drone::Simulation simulation(25);
    const auto& initial = simulation.state();
    REQUIRE(initial.x.front() == -15.0F);
    REQUIRE(initial.y.front() == -15.0F);
    REQUIRE(initial.x.back() == 9.0F);
    REQUIRE(initial.y.back() == 9.0F);

    simulation.takeoff(8.0F);
    simulation.step();
    REQUIRE(simulation.time() == 0.02F);
}

TEST_CASE("strict takeoff and formation trajectories match Python", "[p3][parity][golden]") {
    SECTION("takeoff") { require_trace("phase2_takeoff_hover", false); }
    SECTION("formation") { require_trace("formation_grid", true); }
}
