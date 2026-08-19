#include "render/live/source.hpp"
#include "control/command_center.hpp"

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

TEST_CASE("R8 live pause and speed control simulation time", "[r8][live]") {
    drone::render::LiveSource source(4, drone::BackendKind::cpu_parallel);
    source.set_paused(true);
    source.advance(0.2);
    REQUIRE(source.time() == 0.0);
    source.set_paused(false);
    source.set_speed(2.0);
    source.advance(0.02);
    REQUIRE(source.time() == Catch::Approx(0.04));
    source.set_speed(99.0);
    REQUIRE(source.speed() == 4.0);
    source.set_speed(0.0);
    REQUIRE(source.speed() == 0.25);
}

TEST_CASE("R8 LiveSource owns the CPU command boundary", "[r8][live]") {
    drone::render::LiveSource source(4, drone::BackendKind::cpu_parallel);
    REQUIRE(source.commands_available());
    const drone::CommandRequest request{
        drone::CommandType::set_speed,
        {drone::CommandTargetKind::single, 0, 2},
        {.value = 2.0F}};
    REQUIRE(source.issue_command(request, {}).has_value());
    source.advance(0.04);
    REQUIRE(source.command_center().history().back().status ==
            drone::CommandStatus::completed);
    REQUIRE(source.command_center().history().back().affected_count == 1);
}

TEST_CASE("R10 live operations refresh at a fixed lower rate", "[r10][live]") {
    drone::render::LiveSource source(16, drone::BackendKind::cpu_parallel);
    REQUIRE(source.operations_due());
    source.refresh_operations();
    REQUIRE_FALSE(source.operations_due());
    REQUIRE(source.telemetry().total_count == 16);
    source.advance(0.12);
    source.advance(0.12);
    REQUIRE_FALSE(source.operations_due());
    source.advance(0.04);
    REQUIRE(source.operations_due());
    source.refresh_operations();
    REQUIRE(source.telemetry().timestamp == Catch::Approx(source.time()));
}
