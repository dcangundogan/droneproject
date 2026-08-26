#include "core/backend.hpp"
#include "core/config.hpp"
#include "support/allocation_probe.hpp"

#include <cmath>
#include <cstddef>

#include <catch2/catch_test_macros.hpp>

namespace {

void step(drone::ISwarmBackend& backend, std::size_t count) {
    for (std::size_t iteration = 0; iteration < count; ++iteration) {
        backend.build_neighbors();
        backend.compute_control(0.02F);
        backend.integrate(0.02F);
    }
}

double position_rms(
    const drone::SwarmState& lhs, const drone::SwarmState& rhs
) {
    REQUIRE(lhs.size() == rhs.size());
    double squared_error = 0.0;
    bool discrete_state_equal = true;
    for (std::size_t i = 0; i < lhs.size(); ++i) {
        const double dx = static_cast<double>(lhs.x[i]) - rhs.x[i];
        const double dy = static_cast<double>(lhs.y[i]) - rhs.y[i];
        const double dz = static_cast<double>(lhs.z[i]) - rhs.z[i];
        squared_error += dx * dx + dy * dy + dz * dz;
        discrete_state_equal = discrete_state_equal &&
            lhs.armed[i] == rhs.armed[i] &&
            lhs.crashed[i] == rhs.crashed[i];
    }
    REQUIRE(discrete_state_equal);
    return std::sqrt(squared_error / static_cast<double>(lhs.size()));
}

}  // namespace

TEST_CASE("native benchmark workload matches NumPy PCG64 seed 42", "[grid][workload][phase5]") {
    drone::SimulationConfig config;
    config.num_drones = 3U;
    auto backend = drone::make_backend(
        drone::BackendKind::cpu_parallel, config,
        drone::NeighborSearch::all_pairs
    );
    const auto& state = backend->read_state();
    const float expected_positions[] = {
        27.395605087280273F, -6.112155914306641F, 35.85979080200195F,
        19.73680305480957F, -40.5822639465332F, 47.56223678588867F,
        26.113969802856445F, 28.606430053710938F, -37.188636779785156F,
    };
    const float expected_velocities[] = {
        -0.09922812134027481F, -0.2584039568901062F, 0.8535299897193909F,
        0.28773024678230286F, 0.6455232501029968F, -0.11317159980535507F,
        -0.5455225706100464F, 0.10916957259178162F, -0.8723654747009277F,
    };
    for (std::size_t i = 0; i < 3U; ++i) {
        REQUIRE(state.x[i] == expected_positions[i * 3U]);
        REQUIRE(state.y[i] == expected_positions[i * 3U + 1U]);
        REQUIRE(state.z[i] == expected_positions[i * 3U + 2U]);
        REQUIRE(state.vx[i] == expected_velocities[i * 3U]);
        REQUIRE(state.vy[i] == expected_velocities[i * 3U + 1U]);
        REQUIRE(state.vz[i] == expected_velocities[i * 3U + 2U]);
    }
}

TEST_CASE("P2 backend initialization honors deterministic non-42 seeds", "[p2][seeded][backend]") {
    drone::SimulationConfig first_config;
    first_config.num_drones = 8U;
    first_config.benchmark_seed = 7U;
    auto first = drone::make_backend(
        drone::BackendKind::cpu_parallel, first_config,
        drone::NeighborSearch::all_pairs);
    auto repeat = drone::make_backend(
        drone::BackendKind::cpu_parallel, first_config,
        drone::NeighborSearch::all_pairs);
    auto different_config = first_config;
    different_config.benchmark_seed = 8U;
    auto different = drone::make_backend(
        drone::BackendKind::cpu_parallel, different_config,
        drone::NeighborSearch::all_pairs);

    REQUIRE(first->read_state().x == repeat->read_state().x);
    REQUIRE(first->read_state().y == repeat->read_state().y);
    REQUIRE(first->read_state().z == repeat->read_state().z);
    REQUIRE(first->read_state().x != different->read_state().x);
}

TEST_CASE(
    "CPU spatial grid agrees with all-pairs and preserves discrete state",
    "[cpu][grid][parity][phase5]"
) {
    const auto check_count = [](std::size_t count) {
        drone::SimulationConfig config;
        config.num_drones = count;
        auto all_pairs = drone::make_backend(
            drone::BackendKind::cpu_parallel, config,
            drone::NeighborSearch::all_pairs
        );
        auto grid = drone::make_backend(
            drone::BackendKind::cpu_parallel, config,
            drone::NeighborSearch::spatial_grid
        );
        step(*all_pairs, 20U);
        step(*grid, 20U);
        const double rms = position_rms(
            all_pairs->read_state(), grid->read_state()
        );
        INFO("N=" << count << " grid/all-pairs position RMS: " << rms);
        REQUIRE(rms <= 0.1);
    };

    SECTION("N=100") { check_count(100U); }
    SECTION("N=1000") { check_count(1000U); }
}

TEST_CASE("CPU grid step reuses reset-time storage", "[cpu][grid][allocation][phase5]") {
    drone::SimulationConfig config;
    config.num_drones = 1000U;
    auto backend = drone::make_backend(
        drone::BackendKind::cpu_parallel, config,
        drone::NeighborSearch::spatial_grid
    );
    step(*backend, 1U);
    drone::test::begin_allocation_probe();
    step(*backend, 1U);
    const std::size_t allocations = drone::test::end_allocation_probe();
    REQUIRE(allocations == 0U);
}
