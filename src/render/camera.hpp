#pragma once

#include <cstdint>

#include <glm/glm.hpp>

// Camera for the native renderer. World space is z-up (see coords.hpp); this
// file introduces no axis mapping of its own.

namespace drone::render {

enum class CameraMode { orbit, path_orbit, fixed_viewer_default };

class Camera {
public:
    void set_viewport(int width, int height) noexcept;
    void set_mode(CameraMode mode) noexcept;

    // Interactive input, ignored unless mode == orbit.
    void orbit(float delta_azimuth_radians, float delta_elevation_radians) noexcept;
    void zoom(float scroll_ticks) noexcept;
    void pan(float dx, float dy) noexcept;
    void focus(glm::vec3 world_target) noexcept;
    void reset() noexcept;

    [[nodiscard]] CameraMode mode() const noexcept { return mode_; }
    [[nodiscard]] glm::vec3 target() const noexcept { return target_; }
    [[nodiscard]] float radius() const noexcept { return radius_; }

    // Deterministic: identical frame_index yields an identical matrix, so two
    // profiling runs are comparable. In path_orbit mode this depends solely
    // on frame_index, never on interactive state or prior calls.
    void update(std::uint64_t frame_index) noexcept;

    [[nodiscard]] glm::mat4 view() const noexcept;
    [[nodiscard]] glm::mat4 projection() const noexcept;
    [[nodiscard]] glm::vec3 position() const noexcept;

private:
    CameraMode mode_ = CameraMode::orbit;

    // Interactive orbit state (spherical, about target_).
    float azimuth_radians_ = 0.0F;
    float elevation_radians_ = 0.4363323F;  // ~25 degrees.
    float radius_ = 120.0F;
    glm::vec3 target_{0.0F, 0.0F, 0.0F};

    int width_ = 1;
    int height_ = 1;
    float aspect_ = 1.0F;

    glm::vec3 position_{0.0F, 70.0F, 35.0F};
    glm::mat4 view_{1.0F};
    glm::mat4 projection_{1.0F};
};

}  // namespace drone::render
