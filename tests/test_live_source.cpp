#include "render/live/source.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

TEST_CASE("CPU live source advances fixed-step engine without a replay", "[r3][live]") {
    drone::render::LiveSource source(25, drone::BackendKind::cpu_parallel);
    REQUIRE(source.count() == 25);
    REQUIRE(source.backend_label() == "cpu_par");
    REQUIRE_FALSE(source.device_state().has_value());

    source.advance(0.020);
    REQUIRE(source.steps() == 5);
    REQUIRE(source.time() == Catch::Approx(0.020).margin(1.0e-6));
    const auto frame = source.current();
    REQUIRE(frame.count == 25);
    REQUIRE(frame.x != nullptr);
    REQUIRE(source.drone(0).has_value());
    REQUIRE(source.drone(0)->battery <= 100.0F);
    REQUIRE(source.drone(0)->battery > 99.0F);
    REQUIRE(source.drone(0)->health <= 100.0F);
    REQUIRE(source.drone(0)->battery_health_available);
    REQUIRE(source.obstacles().empty());

    auto obstacle = drone::Obstacle::cylinder({4.0F, 6.0F, 0.0F}, 2.0F, 8.0F);
    source.set_obstacles({obstacle});
    REQUIRE(source.obstacle_generation() == 1);
    REQUIRE(source.obstacles().front().center.x == Catch::Approx(0.0F));
    REQUIRE(source.obstacles().front().center.y == Catch::Approx(10.0F));
    REQUIRE(source.obstacles().front().center.z == Catch::Approx(4.0F));
}
