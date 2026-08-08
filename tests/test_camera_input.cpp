#include "render/camera.hpp"
#include "render/camera_input.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("camera input follows ImGui and gizmo priority", "[r6][camera]") {
    drone::render::Camera camera;
    camera.set_viewport(1600, 900);
    camera.update(0);
    const auto initial = camera.position();

    drone::render::CameraInputFrame captured;
    captured.left_down = true;
    captured.mouse_dx = 100.0F;
    captured.scroll_ticks = 3.0F;
    captured.mouse_captured = true;
    drone::render::apply_camera_input(camera, captured);
    camera.update(1);
    REQUIRE(camera.position() == initial);

    captured.mouse_captured = false;
    captured.gizmo_active = true;
    drone::render::apply_camera_input(camera, captured);
    camera.update(2);
    REQUIRE(camera.position() == initial);

    captured.gizmo_active = false;
    drone::render::apply_camera_input(camera, captured);
    camera.update(3);
    REQUIRE(camera.position() != initial);
}

TEST_CASE("focus and reset obey keyboard capture", "[r6][camera]") {
    drone::render::Camera camera;
    drone::render::CameraInputFrame input;
    input.focus_requested = true;
    input.focus_target = glm::vec3{10.0F, 20.0F, 30.0F};
    input.keyboard_captured = true;
    drone::render::apply_camera_input(camera, input);
    REQUIRE(camera.target() == glm::vec3{0.0F});

    input.keyboard_captured = false;
    drone::render::apply_camera_input(camera, input);
    REQUIRE(camera.target() == *input.focus_target);

    input.focus_requested = false;
    input.reset_requested = true;
    drone::render::apply_camera_input(camera, input);
    REQUIRE(camera.target() == glm::vec3{0.0F});
    REQUIRE(camera.radius() == Catch::Approx(120.0F));
}

TEST_CASE("interactive input cannot perturb scripted cameras", "[r6][camera]") {
    for (const auto mode : {drone::render::CameraMode::path_orbit,
                            drone::render::CameraMode::fixed_viewer_default}) {
        drone::render::Camera expected;
        drone::render::Camera actual;
        expected.set_mode(mode);
        actual.set_mode(mode);

        drone::render::CameraInputFrame input;
        input.left_down = true;
        input.mouse_dx = 80.0F;
        input.mouse_dy = -50.0F;
        input.scroll_ticks = 12.0F;
        input.focus_requested = true;
        input.focus_target = glm::vec3{99.0F};
        input.reset_requested = true;
        drone::render::apply_camera_input(actual, input);

        expected.update(412);
        actual.update(412);
        REQUIRE(actual.position() == expected.position());
        REQUIRE(actual.view() == expected.view());
    }
}
