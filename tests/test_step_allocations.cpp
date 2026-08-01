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
