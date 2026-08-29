#include "sim/simulation.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace {

bool same_positions(const drone::SwarmState& left, const drone::SwarmState& right) {
    return left.x == right.x && left.y == right.y && left.z == right.z;
}

}  // namespace

TEST_CASE("seed 42 preserves the legacy spawn layout exactly", "[p2][seeded]") {
    drone::Simulation implicit_seed(4);
    drone::Simulation explicit_seed(4, drone::NeighborSearch::spatial_grid, 42U);

    REQUIRE(same_positions(implicit_seed.state(), explicit_seed.state()));
    REQUIRE(explicit_seed.state().x[0] == -6.0F);
    REQUIRE(explicit_seed.state().y[0] == -6.0F);
    REQUIRE(explicit_seed.state().x[1] == 0.0F);
    REQUIRE(explicit_seed.state().y[1] == -6.0F);
    REQUIRE(explicit_seed.state().x[2] == -6.0F);
    REQUIRE(explicit_seed.state().y[2] == 0.0F);
    REQUIRE(explicit_seed.state().x[3] == 0.0F);
    REQUIRE(explicit_seed.state().y[3] == 0.0F);
}

TEST_CASE("non-compatibility seeds are repeatable and observable", "[p2][seeded]") {
    drone::Simulation first(25, drone::NeighborSearch::spatial_grid, 7U);
    drone::Simulation repeat(25, drone::NeighborSearch::spatial_grid, 7U);
    drone::Simulation different(25, drone::NeighborSearch::spatial_grid, 8U);

    REQUIRE(same_positions(first.state(), repeat.state()));
    REQUIRE_FALSE(same_positions(first.state(), different.state()));
}

TEST_CASE("seeded spawn perturbations retain safe separation", "[p2][seeded]") {
    drone::Simulation simulation(100, drone::NeighborSearch::spatial_grid, 123456U);
    const auto& state = simulation.state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        REQUIRE(state.z[i] == 0.1F);
        for (std::size_t j = i + 1; j < state.size(); ++j) {
            const float dx = state.x[i] - state.x[j];
            const float dy = state.y[i] - state.y[j];
            REQUIRE(std::sqrt(dx * dx + dy * dy) >= 1.0F);
        }
    }
}
