#pragma once

#include <optional>

#include <glm/vec3.hpp>

namespace drone::render {

class Camera;

struct CameraInputFrame {
    float mouse_dx = 0.0F;
    float mouse_dy = 0.0F;
    float scroll_ticks = 0.0F;
    bool left_down = false;
    bool middle_down = false;
    bool shift_down = false;
    bool mouse_captured = false;
    bool keyboard_captured = false;
    bool gizmo_active = false;
    bool focus_requested = false;
    bool reset_requested = false;
    std::optional<glm::vec3> focus_target;
};

void apply_camera_input(Camera& camera, const CameraInputFrame& input) noexcept;

}  // namespace drone::render
