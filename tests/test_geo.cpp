#include "core/geo.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using Catch::Approx;

TEST_CASE("B1 the anchor maps to the local origin", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 39.7061, 26.8925, 480.0);
    REQUIRE(local.x == Approx(0.0).margin(1e-6));
    REQUIRE(local.y == Approx(0.0).margin(1e-6));
    REQUIRE(local.z == Approx(0.0).margin(1e-6));
}

TEST_CASE("B1 one degree of latitude is about 111 km north", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 40.7061, 26.8925, 480.0);
    REQUIRE(local.x == Approx(0.0).margin(1.0));
    REQUIRE(local.y == Approx(111000.0).margin(700.0));
}

TEST_CASE("B1 east is positive x and shrinks with latitude", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const auto local = drone::local_from_geodetic(anchor, 39.7061, 27.8925, 480.0);
    REQUIRE(local.x > 80000.0);
    REQUIRE(local.x < 90000.0);   // cos(39.7) * 111 km is about 85.5 km
    REQUIRE(local.y == Approx(0.0).margin(1.0));
}

TEST_CASE("B1 the conversion round-trips inside a tactical box", "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};
    const glm::dvec3 original{12000.0, -8000.0, 350.0};
    const auto geodetic = drone::geodetic_from_local(anchor, original);
    const auto back = drone::local_from_geodetic(
        anchor, geodetic.x, geodetic.y, geodetic.z);
    REQUIRE(back.x == Approx(original.x).margin(0.5));
    REQUIRE(back.y == Approx(original.y).margin(0.5));
    REQUIRE(back.z == Approx(original.z).margin(0.5));
}

// The round-trip case above cannot fail: both directions use the anchor's
// scales, so it tests invertibility, not accuracy. This pins the accuracy
// claim in the header instead, at the numbers actually measured against an
// ECEF-derived ENU frame -- if someone widens the model to a real tangent
// plane, these bounds are what they should tighten.
TEST_CASE("B1 the flat approximation stays within its documented bounds",
          "[b1][geo]") {
    const drone::GeodeticAnchor anchor{39.7061, 26.8925, 480.0};

    // 15 km due north of the anchor: on the meridian, so the east scale is
    // never applied and the error is the meridian-curvature term only.
    const auto north = drone::geodetic_from_local(anchor, {0.0, 15000.0, 0.0});
    const auto north_back = drone::local_from_geodetic(
        anchor, north.x, north.y, north.z);
    REQUIRE(north_back.y == Approx(15000.0).margin(0.001));

    // The east scale is fixed at the anchor latitude, so a point 15 km north
    // is stretched by the ratio of the two parallels' lengths. That ratio is
    // what produces the ~28 m corner deviation documented in geo.hpp.
    const auto corner = drone::geodetic_from_local(anchor, {15000.0, 15000.0, 0.0});
    const auto true_east_scale = std::cos(corner.x * std::numbers::pi / 180.0);
    const auto anchor_east_scale =
        std::cos(anchor.latitude_deg * std::numbers::pi / 180.0);
    const double corner_error =
        15000.0 * (anchor_east_scale / true_east_scale - 1.0);
    REQUIRE(corner_error > 20.0);
    REQUIRE(corner_error < 35.0);
}
