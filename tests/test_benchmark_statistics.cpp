#include "core/benchmark_statistics.hpp"

#include <array>
#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

TEST_CASE("P1 benchmark mean and odd median are hand-calculated", "[p1][benchmark][statistics]") {
    const std::array samples{1.0, 2.0, 3.0, 4.0, 5.0};
    const auto result = drone::benchmark::summarize(samples, 0.02);
    REQUIRE(result.sample_count == 5U);
    REQUIRE(result.mean_ms == Catch::Approx(3.0));
    REQUIRE(result.median_ms == Catch::Approx(3.0));
    REQUIRE(result.min_ms == Catch::Approx(1.0));
    REQUIRE(result.max_ms == Catch::Approx(5.0));
}

TEST_CASE("P1 benchmark even median uses linear interpolation", "[p1][benchmark][statistics]") {
    const std::array samples{1.0, 2.0, 3.0, 4.0};
    const auto result = drone::benchmark::summarize(samples, 0.02);
    REQUIRE(result.median_ms == Catch::Approx(2.5));
}

TEST_CASE("P1 benchmark p95 and p99 use the documented R-7 definition", "[p1][benchmark][statistics]") {
    const std::array sorted{1.0, 2.0, 3.0, 4.0, 5.0};
    REQUIRE(drone::benchmark::percentile(sorted, 0.95) == Catch::Approx(4.8));
    REQUIRE(drone::benchmark::percentile(sorted, 0.99) == Catch::Approx(4.96));
}

TEST_CASE("P1 benchmark standard deviation uses the sample denominator", "[p1][benchmark][statistics]") {
    const std::array samples{1.0, 2.0, 3.0, 4.0, 5.0};
    const auto result = drone::benchmark::summarize(samples, 0.02);
    REQUIRE(result.sample_stddev_ms == Catch::Approx(std::sqrt(2.5)));
}

TEST_CASE("P1 RTF is simulated seconds divided by wall seconds", "[p1][benchmark][statistics]") {
    REQUIRE(drone::benchmark::real_time_factor(2.0, 0.5) == Catch::Approx(4.0));
    const std::array samples_ms{10.0, 10.0};
    const auto result = drone::benchmark::summarize(samples_ms, 0.02);
    REQUIRE(result.rtf == Catch::Approx(2.0));
}
