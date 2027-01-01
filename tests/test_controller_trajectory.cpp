#include "sim/simulation.hpp"
#include "support/golden_trace.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace {

void check_trajectory(const std::string& scenario) {
    const auto manifest = std::filesystem::path(DRONE_TEST_DATA_DIR) /
        (scenario + "_n25_seed42.json");
    const auto trace = drone::test::GoldenTrace::load(manifest);
    REQUIRE(trace.tick_count() == 1000);
    REQUIRE(trace.drone_count() == 25);

    drone::Simulation simulation(25);
    simulation.use_legacy_linear_motor_command();
    simulation.reset();
    simulation.takeoff(8.0F);

    double squared_position_error = 0.0;
    std::size_t position_samples = 0;
    float maximum_target_error = 0.0F;
    bool discrete_state_matches = true;
    for (std::size_t tick = 0; tick < trace.tick_count(); ++tick) {
        if (scenario == "phase2_waypoint" && tick == trace.tick_count() / 4U) {
            simulation.set_waypoint(35.0F, 35.0F, 8.0F);
        }
        simulation.step();
        const auto& state = simulation.state();
        for (std::size_t i = 0; i < trace.drone_count(); ++i) {
            const auto expected = trace.drone(tick, i);
            const double dx = static_cast<double>(state.x[i]) - expected[0];
            const double dy = static_cast<double>(state.y[i]) - expected[1];
            const double dz = static_cast<double>(state.z[i]) - expected[2];
            squared_position_error += dx * dx + dy * dy + dz * dz;
            ++position_samples;

            maximum_target_error = std::max({
                maximum_target_error,
                std::abs(state.target_x[i] - expected[6]),
                std::abs(state.target_y[i] - expected[7]),
                std::abs(state.target_z[i] - expected[8]),
            });
            discrete_state_matches = discrete_state_matches &&
                static_cast<float>(state.armed[i]) == expected[11] &&
                static_cast<float>(state.crashed[i]) == expected[12];
        }
    }

    const double rms = std::sqrt(squared_position_error / position_samples);
    std::cout << scenario << " position RMS error: " << rms << " m\n";
    INFO("position RMS error: " << rms << " m");
    REQUIRE(rms <= 0.05);
    REQUIRE(maximum_target_error <= 1.0e-5F);
    REQUIRE(discrete_state_matches);
}

}  // namespace

TEST_CASE("20 second CPU all-pairs trajectories match Python", "[controller][parity][phase2]") {
    SECTION("takeoff and hover") { check_trajectory("phase2_takeoff_hover"); }
    SECTION("waypoint flight") { check_trajectory("phase2_waypoint"); }
}
