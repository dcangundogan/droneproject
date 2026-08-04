#include "core/backend.hpp"
#include "sim/simulation.hpp"

#include <cmath>
#include <cstddef>

#include <catch2/catch_test_macros.hpp>

namespace {

void install_dense_state(drone::Simulation& simulation) {
    auto& state = simulation.mutable_state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.x[i] = static_cast<float>(i % 10U) * 1.5F;
        state.y[i] = static_cast<float>(i / 10U) * 1.5F;
        state.z[i] = 5.0F + static_cast<float>(i % 3U) * 0.5F;
        state.target_x[i] = state.x[i] + 4.0F;
        state.target_y[i] = state.y[i] - 2.0F;
        state.target_z[i] = state.z[i] + 1.0F;
        state.armed[i] = 1U;
    }
}

}  // namespace

TEST_CASE(
    "production CPU grid matches all-pairs APF and crash state",
    "[simulation][grid][parity][phase5]"
) {
    constexpr std::size_t count = 100U;
    drone::Simulation all_pairs(count, drone::NeighborSearch::all_pairs);
    drone::Simulation grid(count, drone::NeighborSearch::spatial_grid);
    install_dense_state(all_pairs);
    install_dense_state(grid);
    for (std::size_t step = 0; step < 20U; ++step) {
        all_pairs.step();
        grid.step();
    }

    const auto& expected = all_pairs.state();
    const auto& actual = grid.state();
    double squared_error = 0.0;
    bool discrete_state_equal = true;
    for (std::size_t i = 0; i < count; ++i) {
        const double dx = static_cast<double>(expected.x[i]) - actual.x[i];
        const double dy = static_cast<double>(expected.y[i]) - actual.y[i];
        const double dz = static_cast<double>(expected.z[i]) - actual.z[i];
        squared_error += dx * dx + dy * dy + dz * dz;
        discrete_state_equal = discrete_state_equal &&
            expected.armed[i] == actual.armed[i] &&
            expected.crashed[i] == actual.crashed[i];
    }
    const double rms = std::sqrt(squared_error / static_cast<double>(count));
    INFO("production grid/all-pairs position RMS: " << rms);
    REQUIRE(rms <= 0.1);
    REQUIRE(discrete_state_equal);
}

TEST_CASE(
    "production crash grid preserves cascade masking exactly",
    "[simulation][grid][crash][phase5]"
) {
    drone::Simulation all_pairs(6U, drone::NeighborSearch::all_pairs);
    drone::Simulation grid(6U, drone::NeighborSearch::spatial_grid);
    const auto install_crashes = [](drone::Simulation& simulation) {
        auto& state = simulation.mutable_state();
        for (std::size_t i = 0; i < state.size(); ++i) {
            state.x[i] = static_cast<float>(i) * 10.0F;
            state.y[i] = 0.0F;
            state.z[i] = 5.0F;
            state.armed[i] = 1U;
            state.crashed[i] = 0U;
        }
        state.x[0] = 0.0F;
        state.x[1] = 0.1F;
        state.x[2] = 10.0F;
        state.x[3] = 10.2F;
        state.x[4] = 20.0F;
        state.x[5] = 20.1F;
        state.crashed[4] = 1U;
        state.armed[4] = 0U;
    };
    install_crashes(all_pairs);
    install_crashes(grid);
    all_pairs.detect_crashes();
    grid.detect_crashes();

    const auto& expected = all_pairs.state();
    const auto& actual = grid.state();
    for (std::size_t i = 0; i < expected.size(); ++i) {
        REQUIRE(expected.armed[i] == actual.armed[i]);
        REQUIRE(expected.crashed[i] == actual.crashed[i]);
    }
    REQUIRE(actual.crashed[0] == 1U);
    REQUIRE(actual.crashed[1] == 1U);
    REQUIRE(actual.crashed[2] == 1U);
    REQUIRE(actual.crashed[3] == 1U);
    REQUIRE(actual.crashed[4] == 1U);
    REQUIRE(actual.crashed[5] == 0U);
}
