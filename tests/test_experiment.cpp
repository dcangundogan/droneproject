#include "app/experiment.hpp"

#include <catch2/catch_test_macros.hpp>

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

TEST_CASE("P2 backend tick sizes preserve current execution semantics", "[p2][experiment]") {
    REQUIRE(drone::tick_seconds_for(drone::BackendKind::cpu_parallel) == 0.02);
    REQUIRE(drone::tick_seconds_for(drone::BackendKind::cuda) == 0.004);
}
