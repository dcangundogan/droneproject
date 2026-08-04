#include "app/options.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("runner accepts the Phase 6 command line", "[phase6][cli]") {
    const char* argv[] = {"drone-sim", "--backend", "gpu", "--all-pairs",
        "--headless", "--drones", "10000", "--duration", "30", "--seed",
        "7", "--scenario", "showcase", "--websocket", "--record", "run.jsonl"};
    const auto options = drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.backend == drone::BackendSelection::gpu);
    REQUIRE(options.neighbor_search == drone::NeighborSearch::all_pairs);
    REQUIRE(options.headless);
    REQUIRE(options.drones == 10000);
    REQUIRE(options.duration == 30.0);
    REQUIRE(options.seed == 7);
    REQUIRE(options.scenario == "showcase");
    REQUIRE(options.websocket);
    REQUIRE(options.recording->filename() == "run.jsonl");
}

TEST_CASE("runner rejects invalid values", "[phase6][cli]") {
    const char* zero[] = {"drone-sim", "--drones", "0"};
    REQUIRE_THROWS_AS(drone::parse_options(3, zero), std::invalid_argument);
    const char* backend[] = {"drone-sim", "--backend", "magic"};
    REQUIRE_THROWS_AS(drone::parse_options(3, backend), std::invalid_argument);
}
