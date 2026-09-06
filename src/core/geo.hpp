#pragma once

#include <glm/glm.hpp>

namespace drone {

// A scenario's geographic origin. The tactical world is a local east-north-up
// tangent plane at this point, so SwarmState stays in metres and neither the
// physics nor the renderer knows that geography exists.
//
// Honest limit. This is an equirectangular approximation of the tangent plane:
// both scales are evaluated once at the ANCHOR latitude, so the mapping is a
// plain linear stretch and is exactly invertible. Measured against a true
// ECEF-derived ENU frame at 39.7 N, the deviation is sub-metre along the
// anchor's own meridian and parallel but grows quadratically off them:
//
//   corner of a 30 km box (+/-15 km):  ~28 m east, ~16 m north
//   corner of a 50 km box (+/-25 km):  ~80 m east, ~43 m north
//
// That is a smooth, slowly varying warp, not noise. It is acceptable here
// because fire spread is driven by terrain GRADIENT and by distances between
// nearby cells, both of which the warp barely changes, and because the DEM
// itself is 30 m posted. It is NOT acceptable for reporting a drone's position
// as a real-world coordinate; anything that publishes geodetic output needs a
// proper ECEF transform, not this.
//
// Earth curvature is dropped entirely: a true tangent plane falls away by
// roughly d^2 / 2R, about 35 m at 15 km and 100 m at 25 km. Altitudes in this
// frame are therefore local, not orthometric, and must not be shown to an
// operator as absolute elevation.
struct GeodeticAnchor {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double ground_altitude_m = 0.0;
};

// Returns (east, north, up) in metres relative to the anchor.
[[nodiscard]] glm::dvec3 local_from_geodetic(
    const GeodeticAnchor& anchor,
    double latitude_deg, double longitude_deg, double altitude_m) noexcept;

// Takes (east, north, up) in metres; returns (latitude_deg, longitude_deg,
// altitude_m). Note the axis order differs from the input above.
[[nodiscard]] glm::dvec3 geodetic_from_local(
    const GeodeticAnchor& anchor, glm::dvec3 local) noexcept;

}  // namespace drone
