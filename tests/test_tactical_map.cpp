#include "render/tactical_map_model.hpp"
#include "render/camera.hpp"
#include "render/camera_input.hpp"

#include "support/allocation_probe.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>

TEST_CASE("R9 tactical map transforms round-trip and zoom at the cursor",
          "[r9][map]") {
    drone::render::TacticalMapView view;
    view.reset(400.0F);
    const glm::vec2 canvas{800.0F, 400.0F};
    const glm::vec2 world{75.0F, -25.0F};
    const glm::vec2 screen = view.world_to_screen(world, canvas);
    const glm::vec2 round_trip = view.screen_to_world(screen, canvas);
    REQUIRE_THAT(round_trip.x, Catch::Matchers::WithinAbs(world.x, 0.001F));
    REQUIRE_THAT(round_trip.y, Catch::Matchers::WithinAbs(world.y, 0.001F));

    const glm::vec2 anchor{620.0F, 130.0F};
    const glm::vec2 before = view.screen_to_world(anchor, canvas);
    view.zoom(3.0F, anchor, canvas);
    const glm::vec2 after = view.screen_to_world(anchor, canvas);
    REQUIRE_THAT(after.x, Catch::Matchers::WithinAbs(before.x, 0.001F));
    REQUIRE_THAT(after.y, Catch::Matchers::WithinAbs(before.y, 0.001F));
    REQUIRE(view.visible_width() < 400.0F);
}

TEST_CASE("R9 tactical map pan uses map coordinates only", "[r9][map]") {
    drone::render::TacticalMapView view;
    view.reset(200.0F);
    view.pan(100.0F, -50.0F, 400.0F, 200.0F);
    const glm::vec2 center_screen = view.world_to_screen(view.center(), {400, 200});
    REQUIRE(center_screen == glm::vec2{200.0F, 100.0F});
    REQUIRE(view.center().x == -50.0F);
    REQUIRE(view.center().y == -25.0F);
}

TEST_CASE("R9 tactical position packing allocates nothing", "[r9][map][allocation]") {
    constexpr std::size_t count = 2000;
    std::array<float, count> x{};
    std::array<float, count> y{};
    std::array<drone::render::TacticalMapPosition, count> output{};
    for (std::size_t index = 0; index < count; ++index) {
        x[index] = static_cast<float>(index);
        y[index] = -static_cast<float>(index);
    }
    drone::render::FrameView frame{};
    frame.count = count;
    frame.x = x.data();
    frame.y = y.data();

    drone::test::begin_allocation_probe();
    const std::size_t packed = drone::render::pack_tactical_map_positions(frame, output);
    const std::size_t allocations = drone::test::end_allocation_probe();
    REQUIRE(packed == count);
    REQUIRE(allocations == 0);
    REQUIRE(output[1999].x == 1999.0F);
    REQUIRE(output[1999].y == -1999.0F);
}

TEST_CASE("R9 captured map gestures cannot move the 3D camera", "[r9][map][camera]") {
    drone::render::Camera camera;
    camera.update(0);
    const glm::vec3 before = camera.position();
    drone::render::CameraInputFrame input;
    input.left_down = true;
    input.middle_down = true;
    input.mouse_dx = 120.0F;
    input.mouse_dy = -70.0F;
    input.scroll_ticks = 5.0F;
    input.mouse_captured = true;
    drone::render::apply_camera_input(camera, input);
    camera.update(1);
    REQUIRE(camera.position() == before);
}
