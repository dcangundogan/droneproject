#include "app/experiment.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <stdexcept>

TEST_CASE("P2 duration converts to an exact fixed tick count", "[p2][experiment]") {
    REQUIRE(drone::tick_count_for_duration(10.0, 0.02) == std::uint64_t{500});
    REQUIRE(drone::tick_count_for_duration(10.0, 0.004) == std::uint64_t{2500});
    REQUIRE(drone::tick_count_for_duration(0.0, 0.02) == std::uint64_t{0});
}

TEST_CASE("P2 duration rejects a partial fixed tick", "[p2][experiment]") {
    REQUIRE_THROWS_AS(drone::tick_count_for_duration(0.01, 0.02), std::invalid_argument);
    REQUIRE_THROWS_AS(drone::tick_count_for_duration(1.0001, 0.02), std::invalid_argument);
}

TEST_CASE("P2 duration rejects a tick count outside uint64", "[p2][experiment]") {
    REQUIRE_THROWS_AS(
        drone::tick_count_for_duration(std::ldexp(1.0, 64), 1.0),
        std::invalid_argument);
}

TEST_CASE("P3 both backends run the end-to-end model on one tick size",
          "[p3][experiment]") {
    // P3 Task 7 unifies headless execution: CUDA no longer runs the 0.004 s
    // simplified backend loop. That cadence survives only inside the P1
    // benchmark, which owns its own timing.
    REQUIRE(drone::tick_seconds_for(drone::BackendKind::cpu_parallel) == 0.02);
    REQUIRE(drone::tick_seconds_for(drone::BackendKind::cuda) == 0.02);
}

TEST_CASE("P2 finite experiment completion requires every requested tick", "[p2][experiment]") {
    REQUIRE(drone::experiment_duration_reached(500U, 500U));
    REQUIRE_FALSE(drone::experiment_duration_reached(500U, 499U));
    REQUIRE(drone::experiment_duration_reached(0U, 17U));
}

TEST_CASE("P2 experiment failure reason includes backend readback health", "[p2][experiment]") {
    REQUIRE(drone::experiment_failure_reason(true, 0U, {}, {}).empty());
    REQUIRE(drone::experiment_failure_reason(false, 0U, {}, {}) == "interrupted");
    REQUIRE(drone::experiment_failure_reason(true, 1U, {}, {}) ==
            "metrics_rows_dropped");
    REQUIRE(drone::experiment_failure_reason(true, 0U, "disk", {}) ==
            "metrics_writer_error");
    REQUIRE(drone::experiment_failure_reason(true, 0U, {}, "cuda") ==
            "backend_readback_error");
}
