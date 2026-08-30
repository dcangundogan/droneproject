#include "app/scenario.hpp"
#include "sim/simulation.hpp"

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

TEST_CASE("P2 scenario lifecycle is observable without exposing steps", "[p2][scenario]") {
    drone::Simulation simulation(4);
    drone::ScenarioRunner idle(simulation, "none", false);
    REQUIRE(idle.step_count() == 0);
    REQUIRE_FALSE(idle.looping());
    REQUIRE(idle.completion_tolerance() == 0.0F);

    drone::ScenarioRunner showcase(simulation, "showcase", true);
    REQUIRE(showcase.step_count() > 0);
    REQUIRE(showcase.step_index() < showcase.step_count());
    REQUIRE(showcase.looping());
    REQUIRE(showcase.completion_tolerance() == 1.0F);
}
