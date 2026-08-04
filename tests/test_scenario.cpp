#include "app/scenario.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("scenario names match the Python runner", "[phase6][scenario]") {
    for (const auto* name : {"none", "demo", "patrol", "survey", "orbit",
                             "showcase", "arrow_dance"}) {
        REQUIRE(drone::ScenarioRunner::valid_name(name));
    }
    REQUIRE_FALSE(drone::ScenarioRunner::valid_name("unknown"));
}

TEST_CASE("scenario issues its first takeoff step", "[phase6][scenario]") {
    drone::Simulation simulation(4);
    drone::ScenarioRunner runner(simulation, "showcase", false);
    runner.tick();
    for (const auto armed : simulation.state().armed) REQUIRE(armed == 1U);
    REQUIRE(runner.step_index() == 0);
}
