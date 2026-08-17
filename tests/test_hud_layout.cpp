#include "render/hud_layout.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

TEST_CASE("HUD defaults stay inside and do not overlap", "[r6][hud]") {
    struct Case { float width; float height; float scale; };
    const std::array cases{
        Case{1280.0F, 720.0F, 1.0F},
        Case{1600.0F, 900.0F, 1.0F},
        Case{2560.0F, 1440.0F, 1.5F},
        Case{3840.0F, 2160.0F, 2.0F},
        Case{1280.0F, 720.0F, 2.0F}};

    for (const auto& item : cases) {
        const auto layout = drone::render::compute_hud_layout(
            item.width, item.height, item.scale);
        const std::array rects{
            layout.performance, layout.help, layout.render_settings,
            layout.drones, layout.drone_detail, layout.editor,
            layout.replay_controls};
        for (const auto& rect : rects) {
            REQUIRE(drone::render::hud_rect_inside(rect, item.width, item.height));
        }
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.editor, layout.performance));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.performance, layout.render_settings));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.performance, layout.help));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.help, layout.replay_controls));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.render_settings, layout.drones));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.drones, layout.drone_detail));
    }
}

TEST_CASE("R8 GCS and editor share the left rail without overlap", "[r8][hud]") {
    for (const auto& size : std::array{
             std::array{1280.0F, 720.0F, 1.0F},
             std::array{1600.0F, 900.0F, 1.0F},
             std::array{3840.0F, 2160.0F, 2.0F}}) {
        const auto layout = drone::render::compute_hud_layout(
            size[0], size[1], size[2], true);
        REQUIRE(drone::render::hud_rect_inside(
            layout.gcs, size[0], size[1]));
        REQUIRE(drone::render::hud_rect_inside(
            layout.editor, size[0], size[1]));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.gcs, layout.editor));
        REQUIRE_FALSE(drone::render::hud_rects_overlap(
            layout.gcs, layout.performance));
    }
}

TEST_CASE("mouse picking retains framebuffer scaling", "[r6][hud]") {
    const auto at_150 = drone::render::framebuffer_mouse_position(
        200.0F, 120.0F, 1.5F, 1.5F);
    REQUIRE(at_150.x == 300);
    REQUIRE(at_150.y == 180);

    const auto at_200 = drone::render::framebuffer_mouse_position(
        200.0F, 120.0F, 2.0F, 2.0F);
    REQUIRE(at_200.x == 400);
    REQUIRE(at_200.y == 240);
}
