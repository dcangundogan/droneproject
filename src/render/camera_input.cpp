#include "render/camera_input.hpp"

#include "render/camera.hpp"

namespace drone::render {

void apply_camera_input(Camera& camera, const CameraInputFrame& input) noexcept {
    if (input.gizmo_active) return;

    if (!input.mouse_captured) {
        constexpr float orbit_sensitivity = 0.005F;
        if (input.middle_down || (input.shift_down && input.left_down)) {
            camera.pan(input.mouse_dx, input.mouse_dy);
        } else if (input.left_down) {
            camera.orbit(-input.mouse_dx * orbit_sensitivity,
                         -input.mouse_dy * orbit_sensitivity);
        }
        if (input.scroll_ticks != 0.0F) camera.zoom(input.scroll_ticks);
    }

    if (!input.keyboard_captured) {
        if (input.reset_requested) camera.reset();
        if (input.focus_requested && input.focus_target.has_value()) {
            camera.focus(*input.focus_target);
        }
    }
}

}  // namespace drone::render
