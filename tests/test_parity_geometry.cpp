#include "sim/parity_geometry.hpp"
#include "sim/physics.hpp"

#include <array>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace {

// Drones on the x axis at the requested coordinates, all live.
drone::SwarmState line_state(const std::vector<float>& xs) {
    drone::SimulationConfig config;
    config.num_drones = xs.size();
    drone::PhysicsEngine physics(config);
    auto state = physics.state();
    for (std::size_t i = 0; i < xs.size(); ++i) {
        state.x[i] = xs[i];
        state.y[i] = 0.0F;
        state.z[i] = 10.0F;
        state.armed[i] = 1U;
        state.crashed[i] = 0U;
    }
    return state;
}

}  // namespace

TEST_CASE("P3 parity gate geometry guards per-pair thresholds on any pair",
          "[p3][parity gate][threshold]") {
    // The closest pair is 0.31 m apart, just outside the crash trigger.
    const auto state = line_state({0.0F, 0.31F, 40.0F});
    const auto geometry = drone::measure_guard_geometry(state, {});
    REQUIRE(geometry.closest_gap_to_crash == Catch::Approx(0.01).margin(1e-6));
    // Some pair is 0.31 m apart, so the 2 m warning gap is 1.69 m.
    REQUIRE(geometry.closest_gap_to_warning == Catch::Approx(1.69).margin(1e-6));
}

TEST_CASE("P3 parity gate geometry guards exactness on the closest pair only",
          "[p3][parity gate][threshold]") {
    // One distant pair sits exactly on the 8 m search limit, but the closest
    // pair is 1 m apart. The exactness flag depends only on the closest pair,
    // so this state is not ambiguous for it.
    const auto state = line_state({0.0F, 1.0F, 9.0F});
    const auto geometry = drone::measure_guard_geometry(state, {});
    REQUIRE(geometry.closest_gap_to_exact_separation ==
            Catch::Approx(7.0).margin(1e-6));
    REQUIRE(geometry.closest_gap_to_exact_separation >
            drone::parity::pair_margin(60.0));

    // Move the closest pair onto the limit and the guard does trigger.
    const auto borderline = line_state({0.0F, 8.0F, 40.0F});
    const auto near = drone::measure_guard_geometry(borderline, {});
    REQUIRE(near.closest_gap_to_exact_separation ==
            Catch::Approx(0.0).margin(1e-6));
}

TEST_CASE("P3 parity gate geometry ignores wrecks and measures obstacles",
          "[p3][parity gate][threshold]") {
    auto state = line_state({0.0F, 0.31F, 40.0F});
    state.crashed[1] = 1U;
    const auto geometry = drone::measure_guard_geometry(state, {});
    // With the near neighbour wrecked, the closest live pair is 40 m apart.
    REQUIRE(geometry.closest_gap_to_crash == Catch::Approx(39.7).margin(1e-6));

    // The obstacle guard reports the closest approach to a surface: a drone at
    // x=0 is 2 m outside a unit sphere centred at x=3.
    const std::array obstacles{
        drone::Obstacle::sphere({3.0F, 0.0F, 10.0F}, 1.0F)};
    const auto with_obstacle = drone::measure_guard_geometry(
        line_state({0.0F}), obstacles);
    REQUIRE(with_obstacle.closest_abs_obstacle_sdf ==
            Catch::Approx(2.0).margin(1e-5));
}
