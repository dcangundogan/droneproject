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

TEST_CASE("runner accepts the P2 experiment command line", "[p2][cli]") {
    const char* argv[] = {
        "drone-sim", "--sim-duration", "10", "--metrics", "raw.csv",
        "--metadata", "run.json", "--metrics-period", "0.5", "--seed", "9"
    };
    const auto options = drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.duration == 10.0);
    REQUIRE(options.metrics->filename() == "raw.csv");
    REQUIRE(options.metadata->filename() == "run.json");
    REQUIRE(options.metrics_period == 0.5);
    REQUIRE(options.seed == 9U);
}

TEST_CASE("runner keeps duration as a compatible P2 alias", "[p2][cli]") {
    const char* equal[] = {
        "drone-sim", "--duration", "10", "--sim-duration", "10"
    };
    REQUIRE(drone::parse_options(static_cast<int>(std::size(equal)), equal).duration == 10.0);

    const char* conflict[] = {
        "drone-sim", "--duration", "10", "--sim-duration", "11"
    };
    REQUIRE_THROWS_AS(
        drone::parse_options(static_cast<int>(std::size(conflict)), conflict),
        std::invalid_argument);
}

TEST_CASE("runner enforces bounded experiment output", "[p2][cli]") {
    const char* missing_duration[] = {"drone-sim", "--metrics", "raw.csv"};
    REQUIRE_THROWS_AS(
        drone::parse_options(static_cast<int>(std::size(missing_duration)), missing_duration),
        std::invalid_argument);

    const char* metadata_without_metrics[] = {"drone-sim", "--metadata", "run.json"};
    REQUIRE_THROWS_AS(
        drone::parse_options(
            static_cast<int>(std::size(metadata_without_metrics)), metadata_without_metrics),
        std::invalid_argument);

    const char* invalid_period[] = {
        "drone-sim", "--sim-duration", "1", "--metrics", "raw.csv",
        "--metrics-period", "0"
    };
    REQUIRE_THROWS_AS(
        drone::parse_options(static_cast<int>(std::size(invalid_period)), invalid_period),
        std::invalid_argument);

    const char* defaults[] = {"drone-sim"};
    REQUIRE(drone::parse_options(1, defaults).metrics_period == 0.25);
}

TEST_CASE("runner accepts the P4 controller axis", "[p4][cli]") {
    const char* argv[] = {
        "drone-sim", "--controller", "apf-no-tangent", "--drones", "100"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.controller == drone::ControllerAblation::apf_no_tangent);
}

TEST_CASE("runner defaults the controller axis to the full APF controller",
          "[p4][cli]") {
    const char* argv[] = {"drone-sim", "--drones", "100"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.controller == drone::ControllerAblation::apf_full);
}

TEST_CASE("runner rejects an unknown controller", "[p4][cli]") {
    const char* unknown[] = {"drone-sim", "--controller", "unknown-controller"};
    REQUIRE_THROWS_AS(drone::parse_options(3, unknown), std::invalid_argument);
    const char* missing[] = {"drone-sim", "--controller"};
    REQUIRE_THROWS_AS(drone::parse_options(2, missing), std::invalid_argument);
}

TEST_CASE("runner accepts the P4 density axis", "[p4][cli]") {
    const char* argv[] = {"drone-sim", "--formation-spacing", "6.0"};
    const auto options =
        drone::parse_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.formation_spacing == 6.0F);
    const char* defaults[] = {"drone-sim"};
    REQUIRE(drone::parse_options(1, defaults).formation_spacing == 0.0F);
    const char* large_finite[] = {
        "drone-sim", "--formation-spacing", "1e14", "--drones", "10000"};
    REQUIRE(drone::parse_options(5, large_finite).formation_spacing == 1e14F);
}

TEST_CASE("runner rejects a non-positive formation spacing", "[p4][cli]") {
    for (const char* value : {"0", "-1", "nan", "inf", "1e39", "1e20", "1e-50", "6m"}) {
        INFO(value);
        const char* argv[] = {"drone-sim", "--formation-spacing", value};
        REQUIRE_THROWS_AS(drone::parse_options(3, argv), std::invalid_argument);
    }
    const char* missing[] = {"drone-sim", "--formation-spacing"};
    REQUIRE_THROWS_AS(drone::parse_options(2, missing), std::invalid_argument);
    const char* count_first[] = {
        "drone-sim", "--drones", "10000", "--formation-spacing", "1e15"};
    REQUIRE_THROWS_AS(drone::parse_options(5, count_first), std::invalid_argument);
    const char* count_last[] = {
        "drone-sim", "--formation-spacing", "1e15", "--drones", "10000"};
    REQUIRE_THROWS_AS(drone::parse_options(5, count_last), std::invalid_argument);
}

TEST_CASE("A0 the websocket publisher binds loopback by default", "[a0][options]") {
    const char* argv[] = {"drone-sim", "--websocket"};
    const auto options = drone::parse_options(2, argv);
    REQUIRE(options.websocket);
    REQUIRE(options.websocket_host == "127.0.0.1");
}

TEST_CASE("A0 a wider bind is an explicit opt-in", "[a0][options]") {
    const char* argv[] = {"drone-sim", "--websocket", "--websocket-host", "0.0.0.0"};
    const auto options = drone::parse_options(4, argv);
    REQUIRE(options.websocket_host == "0.0.0.0");
}
