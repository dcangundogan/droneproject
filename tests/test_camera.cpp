#include "render/camera.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

using Catch::Approx;

TEST_CASE("the scripted path is deterministic and periodic", "[r0][camera]") {
    drone::render::Camera a;
    drone::render::Camera b;
    a.set_viewport(1920, 1080);
    b.set_viewport(1920, 1080);
    a.set_mode(drone::render::CameraMode::path_orbit);
    b.set_mode(drone::render::CameraMode::path_orbit);

    a.update(412);
    b.update(412);
    REQUIRE(a.view() == b.view());
    REQUIRE(a.position() == b.position());

    // 900-frame period.
    a.update(0);
    const glm::vec3 start = a.position();
    a.update(900);
    REQUIRE(a.position().x == Approx(start.x).margin(1e-4));
    REQUIRE(a.position().y == Approx(start.y).margin(1e-4));

    // Halfway round is diametrically opposite.
    a.update(450);
    REQUIRE(a.position().x == Approx(-start.x).margin(1e-3));
}

TEST_CASE("the fixed mode reproduces the browser viewer camera", "[r0][camera]") {
    drone::render::Camera camera;
    camera.set_viewport(1600, 900);
    camera.set_mode(drone::render::CameraMode::fixed_viewer_default);
    camera.update(0);
    // Three [0, 35, 70] -> world (0, 70, 35): SceneRoot.tsx:252.
    REQUIRE(camera.position().x == Approx(0.0F).margin(1e-5));
    REQUIRE(camera.position().y == Approx(70.0F).margin(1e-5));
    REQUIRE(camera.position().z == Approx(35.0F).margin(1e-5));
}

TEST_CASE("elevation and radius are clamped", "[r0][camera]") {
    drone::render::Camera camera;
    camera.set_viewport(800, 600);
    camera.set_mode(drone::render::CameraMode::orbit);

    // Straight up would make the view matrix degenerate against world_up.
    camera.orbit(0.0F, 100.0F);
    camera.update(0);
    const glm::mat4 up_view = camera.view();
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) REQUIRE(std::isfinite(up_view[c][r]));
    }

    camera.zoom(-10000.0F);
    camera.update(1);
    REQUIRE(glm::length(camera.position()) < 2000.0F);
}

TEST_CASE("projection honours aspect ratio", "[r0][camera]") {
    drone::render::Camera wide;
    drone::render::Camera tall;
    wide.set_viewport(1920, 1080);
    tall.set_viewport(1080, 1920);
    wide.update(0);
    tall.update(0);
    REQUIRE(wide.projection()[0][0] != tall.projection()[0][0]);
    // A zero-height viewport must not divide by zero.
    drone::render::Camera degenerate;
    degenerate.set_viewport(100, 0);
    degenerate.update(0);
    REQUIRE(std::isfinite(degenerate.projection()[0][0]));
}

TEST_CASE("interactive zoom is proportional and remains clamped", "[r6][camera]") {
    drone::render::Camera camera;
    const float initial = camera.radius();
    camera.zoom(1.0F);
    const float first = camera.radius();
    camera.zoom(1.0F);
    const float second = camera.radius();

    REQUIRE(first / initial == Approx(second / first).margin(1.0e-5F));
    camera.zoom(10000.0F);
    REQUIRE(camera.radius() == Approx(2.0F));
    camera.zoom(-10000.0F);
    REQUIRE(camera.radius() == Approx(1200.0F));
}
