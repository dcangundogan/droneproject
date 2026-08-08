#include "render/camera.hpp"
#include "render/coords.hpp"

#include <cmath>
#include <cstdint>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

namespace drone::render {
namespace {

// Elevation is clamped strictly inside +/-90 degrees so the view direction
// never becomes exactly parallel to world_up, which would make glm::lookAt
// produce NaNs.
constexpr float kMinElevationDeg = -89.0F;
constexpr float kMaxElevationDeg = 89.0F;

constexpr float kMinRadius = 2.0F;
constexpr float kMaxRadius = 1200.0F;
constexpr float kDefaultAzimuthRadians = 0.0F;
constexpr float kDefaultElevationRadians = 0.4363323F;
constexpr float kDefaultRadius = 120.0F;
constexpr glm::vec3 kDefaultTarget{0.0F, 0.0F, 0.0F};

// path_orbit: deterministic scripted path for reproducible profiling.
constexpr float kPathOrbitRadius = 180.0F;
constexpr float kPathOrbitElevationDeg = 25.0F;
constexpr glm::vec3 kPathOrbitTarget{0.0F, 0.0F, 20.0F};
constexpr std::uint64_t kPathOrbitPeriodFrames = 900;

// fixed_viewer_default: the retired Three.js viewer's default camera,
// SceneRoot.tsx:252, eye [0, 35, 70] converted world_from_three -> (0, 70, 35).
constexpr glm::vec3 kFixedViewerEye{0.0F, 70.0F, 35.0F};
constexpr float kFixedViewerFovDegrees = 55.0F;
constexpr float kFixedViewerNear = 0.1F;
constexpr float kFixedViewerFar = 2000.0F;

[[nodiscard]] float clamp_elevation_radians(float elevation_radians) noexcept {
    return glm::clamp(elevation_radians, glm::radians(kMinElevationDeg), glm::radians(kMaxElevationDeg));
}

[[nodiscard]] glm::vec3 spherical_to_cartesian(glm::vec3 target, float azimuth_radians, float elevation_radians,
                                                float radius) noexcept {
    const float cos_elevation = std::cos(elevation_radians);
    const float sin_elevation = std::sin(elevation_radians);
    const float cos_azimuth = std::cos(azimuth_radians);
    const float sin_azimuth = std::sin(azimuth_radians);
    return target + radius * glm::vec3(cos_elevation * cos_azimuth, cos_elevation * sin_azimuth, sin_elevation);
}

}  // namespace

void Camera::set_viewport(int width, int height) noexcept {
    width_ = width;
    height_ = height;
    // Guard against a zero or negative height (e.g. a minimized window)
    // instead of dividing by zero.
    aspect_ = height > 0 ? static_cast<float>(width) / static_cast<float>(height) : 1.0F;
}

void Camera::set_mode(CameraMode mode) noexcept { mode_ = mode; }

void Camera::orbit(float delta_azimuth_radians, float delta_elevation_radians) noexcept {
    if (mode_ != CameraMode::orbit) return;
    azimuth_radians_ += delta_azimuth_radians;
    elevation_radians_ = clamp_elevation_radians(elevation_radians_ + delta_elevation_radians);
}

void Camera::zoom(float scroll_ticks) noexcept {
    if (mode_ != CameraMode::orbit) return;
    constexpr float zoom_rate = 0.12F;
    const float exponent = glm::clamp(
        -scroll_ticks * zoom_rate, -20.0F, 20.0F);
    radius_ = glm::clamp(
        radius_ * std::exp(exponent),
        kMinRadius, kMaxRadius);
}

void Camera::pan(float dx, float dy) noexcept {
    if (mode_ != CameraMode::orbit) return;
    // Translate the orbit target in the camera's local horizontal-right and
    // world-up directions, scaled by the current radius so the pan speed
    // feels consistent whether zoomed in or out.
    const float pan_speed = radius_ * 0.001F;
    const glm::vec3 right{-std::sin(azimuth_radians_), std::cos(azimuth_radians_), 0.0F};
    target_ += right * (-dx * pan_speed) + world_up * (dy * pan_speed);
}

void Camera::focus(glm::vec3 world_target) noexcept {
    if (mode_ != CameraMode::orbit) return;
    target_ = world_target;
}

void Camera::reset() noexcept {
    if (mode_ != CameraMode::orbit) return;
    azimuth_radians_ = kDefaultAzimuthRadians;
    elevation_radians_ = kDefaultElevationRadians;
    radius_ = kDefaultRadius;
    target_ = kDefaultTarget;
}

void Camera::update(std::uint64_t frame_index) noexcept {
    glm::vec3 eye;
    glm::vec3 target;
    switch (mode_) {
        case CameraMode::path_orbit: {
            // Pure function of frame_index: no read of interactive state, no
            // dependence on prior calls, so two profiling runs that request
            // the same frame_index get a bit-identical matrix.
            const float azimuth_radians = 2.0F * glm::pi<float>() *
                                           static_cast<float>(frame_index % kPathOrbitPeriodFrames) /
                                           static_cast<float>(kPathOrbitPeriodFrames);
            target = kPathOrbitTarget;
            eye = spherical_to_cartesian(target, azimuth_radians, glm::radians(kPathOrbitElevationDeg),
                                          kPathOrbitRadius);
            break;
        }
        case CameraMode::fixed_viewer_default:
            target = glm::vec3(0.0F);
            eye = kFixedViewerEye;
            break;
        case CameraMode::orbit:
        default:
            target = target_;
            eye = spherical_to_cartesian(target_, azimuth_radians_, elevation_radians_, radius_);
            break;
    }

    position_ = eye;
    view_ = glm::lookAt(eye, target, world_up);
    projection_ = glm::perspective(glm::radians(kFixedViewerFovDegrees), aspect_, kFixedViewerNear, kFixedViewerFar);
}

glm::mat4 Camera::view() const noexcept { return view_; }

glm::mat4 Camera::projection() const noexcept { return projection_; }

glm::vec3 Camera::position() const noexcept { return position_; }

}  // namespace drone::render
