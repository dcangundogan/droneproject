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
    // The startup sequence targets every drone, so it is cleared first: this
    // case is about the command boundary, not about queue ordering.
    source.abort_all();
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

#ifdef DRONE_HAS_CUDA_SIMULATION

#include "sim/obstacles.hpp"

#include <cuda_runtime_api.h>

namespace {

bool live_cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

}  // namespace

TEST_CASE("P3 CUDA live source runs the full model on 20 ms ticks",
          "[p3][cuda][live]") {
    if (!live_cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::render::LiveSource source(64, drone::BackendKind::cuda);
    REQUIRE(source.backend() == drone::BackendKind::cuda);
    REQUIRE(source.commands_available());

    // A partial control tick must not advance the full model at all.
    source.advance(0.010);
    REQUIRE(source.steps() == 0);
    REQUIRE(source.time() == 0.0);

    // One complete 20 ms tick advances exactly five physics substeps.
    source.advance(0.010);
    REQUIRE(source.steps() == 5);
    REQUIRE(source.time() == Catch::Approx(0.020));

    source.advance(0.020);
    REQUIRE(source.steps() == 10);
    REQUIRE(source.time() == Catch::Approx(0.040));
}

TEST_CASE("P3 CUDA live source keeps rendering zero-copy", "[p3][cuda][live]") {
    if (!live_cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::render::LiveSource source(64, drone::BackendKind::cuda);
    source.advance(0.020);

    const auto device = source.device_state();
    REQUIRE(device.has_value());
    REQUIRE(device->positions_xyz != nullptr);
    REQUIRE(device->velocities_xyz != nullptr);
    REQUIRE(device->count == 64);

    // The host frame carries time and count but never device-backed state, so
    // a render frame cannot trigger a device-to-host copy.
    const auto frame = source.current();
    REQUIRE(frame.count == 64);
    // The host frame must not carry device memory under a host pointer type.
    REQUIRE(reinterpret_cast<const void*>(frame.x) !=
            reinterpret_cast<const void*>(device->positions_xyz));
    REQUIRE(reinterpret_cast<const void*>(frame.x) !=
            reinterpret_cast<const void*>(device->velocities_xyz));
    REQUIRE(frame.x == nullptr);
    REQUIRE(frame.y == nullptr);
    REQUIRE(frame.z == nullptr);
    REQUIRE(frame.armed == nullptr);
    REQUIRE(frame.crashed == nullptr);
}

TEST_CASE("P3 CUDA live source accepts obstacles and commands",
          "[p3][cuda][live]") {
    if (!live_cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::render::LiveSource source(16, drone::BackendKind::cuda);
    std::vector<drone::Obstacle> obstacles{
        drone::Obstacle::sphere({30.0F, 30.0F, 6.0F}, 2.0F)};
    source.set_obstacles(obstacles);
    REQUIRE(source.obstacles().size() == 1);
    REQUIRE(source.obstacle_generation() != 0);

    // The startup sequence targets every drone, so it is cleared first: this
    // case is about the command boundary, not about queue ordering.
    source.abort_all();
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


TEST_CASE("P3 CUDA telemetry keeps the render tick moving while a copy is "
          "still in flight", "[p3][cuda][live][readback]") {
    if (!live_cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::render::LiveSource source(32, drone::BackendKind::cuda);
    source.advance(0.02);

    // The first prepare only starts the copy. It must not block, and it must
    // not publish a snapshot yet.
    REQUIRE(source.operations_due());
    source.prepare_operations();
    REQUIRE_FALSE(source.operations_prepared());

    // A render frame proceeds regardless: the frame view and the device view
    // are both available while the copy is outstanding.
    REQUIRE(source.current().count == 32);
    REQUIRE(source.device_state().has_value());

    // Refreshing while the copy is outstanding returns without stalling and
    // without publishing; the sample stays due until the copy lands.
    bool consumed = false;
    for (int attempt = 0; attempt < 1000 && !consumed; ++attempt) {
        source.refresh_operations();
        consumed = !source.operations_due();
    }
    REQUIRE(consumed);
    REQUIRE(source.telemetry().total_count == 32);
    REQUIRE_FALSE(source.operations_due());
}

TEST_CASE("P3 CUDA per-drone inspection uses the completed snapshot",
          "[p3][cuda][live][readback]") {
    if (!live_cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::render::LiveSource source(16, drone::BackendKind::cuda);

    // Before the first completed readback there is no host state to report,
    // and no per-drone synchronous copy is issued to invent one.
    REQUIRE_FALSE(source.drone(0).has_value());

    source.advance(0.02);
    for (int attempt = 0; attempt < 1000; ++attempt) {
        source.prepare_operations();
        if (source.operations_prepared()) break;
    }
    source.refresh_operations();

    const auto telemetry = source.drone(0);
    REQUIRE(telemetry.has_value());
    REQUIRE(telemetry->battery_health_available);
    REQUIRE_FALSE(source.drone(16).has_value());
}

#endif  // DRONE_HAS_CUDA_SIMULATION

TEST_CASE("A1 LiveSource exposes cancellation without an ISwarmControl", "[a1][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu_parallel);
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {30, 30, 8, 0}};
    const auto id = live.issue_command(move, {});
    REQUIRE(id.has_value());
    live.advance(0.02);
    live.abort_all();
    REQUIRE(live.command_center().pending_count() == 0U);
}

TEST_CASE("A3 changing the default altitude leaves a command record", "[a3][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu_parallel);
    live.advance(0.02);
    const std::size_t before = live.command_center().history().size();

    live.set_default_altitude(14.0F);
    live.advance(0.02);

    REQUIRE(live.command_center().history().size() > before);
    const auto& record = live.command_center().history().back();
    REQUIRE(record.type == drone::CommandType::set_altitude);
    REQUIRE(record.parameters.value == Catch::Approx(14.0F));
}

TEST_CASE("A3 a pack switch before the first tick re-arms the startup sequence",
          "[a3][live]") {
    // The startup altitude arrives before any drone has moved, so the queued
    // startup sequence is replaced rather than corrected in flight.
    drone::render::LiveSource live(16, drone::BackendKind::cpu_parallel);
    live.set_default_altitude(12.0F);
    REQUIRE(live.command_center().pending_count() == 2U);
    const auto& history = live.command_center().history();
    REQUIRE(history.size() == 4U);
    REQUIRE(history[0].status == drone::CommandStatus::aborted);
    REQUIRE(history[1].status == drone::CommandStatus::aborted);
    REQUIRE(history[2].type == drone::CommandType::takeoff);
    REQUIRE(history[2].parameters.value == Catch::Approx(12.0F));
    REQUIRE(history[3].type == drone::CommandType::move_to);
    REQUIRE(history[3].parameters.z == Catch::Approx(12.0F));
}

TEST_CASE("A3 startup is an issued command sequence, not a direct mutation",
          "[a3][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu_parallel);
    REQUIRE(live.command_center().pending_count() == 2U);   // takeoff + waypoint
    live.advance(0.02);
    REQUIRE(live.command_center().history().size() >= 2U);
    REQUIRE(live.command_center().history().front().type ==
            drone::CommandType::takeoff);
    REQUIRE(live.command_center().history().front().status ==
            drone::CommandStatus::executing);
}
