#include "core/geo.hpp"

#include <cmath>
#include <numbers>

namespace drone {
namespace {

// WGS-84 semi-major axis and first-eccentricity squared.
constexpr double earth_radius_m = 6378137.0;
constexpr double eccentricity_squared = 0.00669437999014;

[[nodiscard]] double radians(double degrees) noexcept {
    return degrees * std::numbers::pi / 180.0;
}

// Metres per degree at this latitude, using the meridian and prime-vertical
// radii of curvature rather than a spherical earth. A sphere is roughly 0.5%
// wrong in latitude at these values, which is 550 m over one degree -- enough
// to misplace a fire perimeter.
struct MetresPerDegree {
    double north = 0.0;
    double east = 0.0;
};

[[nodiscard]] MetresPerDegree scale_at(double latitude_deg) noexcept {
    const double lat = radians(latitude_deg);
    const double sin_lat = std::sin(lat);
    const double denominator = 1.0 - eccentricity_squared * sin_lat * sin_lat;
    const double meridian =
        earth_radius_m * (1.0 - eccentricity_squared) /
        std::pow(denominator, 1.5);
    const double prime_vertical = earth_radius_m / std::sqrt(denominator);
    return {meridian * std::numbers::pi / 180.0,
            prime_vertical * std::cos(lat) * std::numbers::pi / 180.0};
}

}  // namespace

glm::dvec3 local_from_geodetic(
    const GeodeticAnchor& anchor,
    double latitude_deg, double longitude_deg, double altitude_m) noexcept {
    const MetresPerDegree scale = scale_at(anchor.latitude_deg);
    return {
        (longitude_deg - anchor.longitude_deg) * scale.east,
        (latitude_deg - anchor.latitude_deg) * scale.north,
        altitude_m - anchor.ground_altitude_m,
    };
}

glm::dvec3 geodetic_from_local(
    const GeodeticAnchor& anchor, glm::dvec3 local) noexcept {
    const MetresPerDegree scale = scale_at(anchor.latitude_deg);
    return {
        anchor.latitude_deg + local.y / scale.north,
        anchor.longitude_deg + local.x / scale.east,
        anchor.ground_altitude_m + local.z,
    };
}

}  // namespace drone
