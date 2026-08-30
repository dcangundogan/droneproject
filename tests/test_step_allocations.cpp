#include "sim/simulation.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("fixed-step loop performs no heap allocations", "[allocation][phase2]") {
    drone::Simulation simulation(25);
    simulation.reset();
    simulation.takeoff(8.0F);
    simulation.step();

    drone::test::begin_allocation_probe();
    simulation.step();
    const auto allocations = drone::test::end_allocation_probe();

    REQUIRE(allocations == 0);
}

#ifdef DRONE_HAS_CUDA_SIMULATION

#include <cuda_runtime_api.h>

TEST_CASE("P3 warmed CUDA control, physics, and readback initiation do not "
          "allocate", "[allocation][p3][cuda]") {
    int devices = 0;
    if (cudaGetDeviceCount(&devices) != cudaSuccess || devices == 0) {
        SKIP("CUDA runtime/device unavailable");
    }
    drone::Simulation simulation(64, drone::BackendKind::cuda);
    simulation.takeoff(8.0F);
    // Warm the upload caches, the grid, and the CUDA runtime's own lazy
    // allocations before the probe opens.
    for (int tick = 0; tick < 3; ++tick) simulation.step();
    simulation.begin_state_readback();
    while (!simulation.state_readback_ready()) {}
    (void)simulation.finish_state_readback();

    drone::test::begin_allocation_probe();
    simulation.step();
    simulation.begin_state_readback();
    const auto allocations = drone::test::end_allocation_probe();

    REQUIRE(allocations == 0);
}

#endif  // DRONE_HAS_CUDA_SIMULATION
