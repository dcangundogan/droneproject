#include "control/operations_monitor.hpp"
#include "sim/simulation.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>

namespace {

drone::SwarmState telemetry_state(std::size_t count) {
    drone::SwarmState state;
    state.resize(count);
    for (std::size_t index = 0; index < count; ++index) {
        state.armed[index] = 1U;
        state.battery[index] = 100.0F;
        state.health[index] = 100.0F;
    }
    return state;
}

}  // namespace

TEST_CASE("R10 telemetry aggregates only real active state", "[r10][telemetry]") {
    auto state = telemetry_state(3);
    state.x[0] = 0.0F; state.y[0] = 0.0F; state.z[0] = 2.0F;
    state.x[1] = 1.0F; state.y[1] = 0.0F; state.z[1] = 4.0F;
    state.x[2] = 100.0F; state.y[2] = 0.0F; state.z[2] = 50.0F;
    state.vx[0] = 3.0F;
    state.vy[1] = 4.0F;
    state.target_x[0] = 0.0F; state.target_z[0] = 2.0F;
    state.target_x[1] = 4.0F; state.target_z[1] = 4.0F;
    state.crashed[2] = 1U;
    state.armed[2] = 0U;

    drone::OperationsMonitor monitor(3);
    monitor.update(state, 1.25, 0, {});
    const auto& telemetry = monitor.telemetry();
    REQUIRE(telemetry.timestamp == 1.25);
    REQUIRE(telemetry.total_count == 3);
    REQUIRE(telemetry.active_count == 2);
    REQUIRE(telemetry.average_altitude == Catch::Approx(3.0F));
    REQUIRE(telemetry.average_speed == Catch::Approx(3.5F));
    REQUIRE(telemetry.center_x == Catch::Approx(0.5F));
    REQUIRE(telemetry.center_y == Catch::Approx(0.0F));
    REQUIRE(telemetry.center_z == Catch::Approx(3.0F));
    REQUIRE(telemetry.swarm_radius == Catch::Approx(std::sqrt(1.25F)));
    REQUIRE(telemetry.minimum_separation == Catch::Approx(std::sqrt(5.0F)));
    REQUIRE(telemetry.minimum_separation_exact);
    REQUIRE(telemetry.average_formation_error == Catch::Approx(1.5F));
    REQUIRE(telemetry.separation_warning_pairs == 0);
}

TEST_CASE("R10 SpatialGrid telemetry counts separation pairs once",
          "[r10][telemetry][spatial-grid]") {
    auto state = telemetry_state(2000);
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.x[index] = static_cast<float>(index % 50U) * 20.0F;
        state.y[index] = static_cast<float>(index / 50U) * 20.0F;
    }
    state.x[1] = state.x[0] + 0.5F;
    state.y[1] = state.y[0];

    drone::OperationsMonitor monitor(state.size());
    monitor.update(state, 0.0, 0, {});
    REQUIRE(monitor.telemetry().minimum_separation == Catch::Approx(0.5F));
    REQUIRE(monitor.telemetry().minimum_separation_exact);
    REQUIRE(monitor.telemetry().separation_warning_pairs == 1);
}

TEST_CASE("R10 mass violations and crashes produce bounded aggregate events",
          "[r10][events]") {
    auto state = telemetry_state(2000);
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.x[index] = static_cast<float>(index % 20U) * 0.1F;
        state.y[index] = static_cast<float>(index / 20U) * 0.1F;
    }
    drone::OperationsMonitor monitor(state.size());
    monitor.update(state, 0.0, 0, {});
    REQUIRE(monitor.events().size() == 1);
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::separation_warning);
    REQUIRE(monitor.events().newest(0)->count > 2000);

    monitor.update(state, 0.25, 0, {});
    REQUIRE(monitor.events().size() == 1);
    for (std::size_t index = 0; index < 100; ++index) state.crashed[index] = 1U;
    monitor.update(state, 0.5, 0, {});
    REQUIRE(monitor.events().size() == 2);
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::crash_batch);
    REQUIRE(monitor.events().newest(0)->count == 100);

    drone::BoundedEventLog log;
    for (std::size_t index = 0;
         index < drone::BoundedEventLog::maximum_events + 20U; ++index) {
        log.push({index + 1U, static_cast<double>(index),
                  drone::OperationEventKind::crash});
    }
    REQUIRE(log.size() == drone::BoundedEventLog::maximum_events);
    REQUIRE(log.newest(0)->sequence ==
            drone::BoundedEventLog::maximum_events + 20U);
}

TEST_CASE("R10 transition and command terminal states become real events",
          "[r10][events][commands]") {
    drone::Simulation simulation(1);
    simulation.mutable_state().armed[0] = 1U;
    drone::CommandCenter center;
    drone::OperationsMonitor monitor(1);
    monitor.update(simulation.state(), 0.0, 0, center.history());
    monitor.update(simulation.state(), 0.1, 2, center.history());
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::transition_phase);
    REQUIRE(monitor.events().newest(0)->subject_id == 2);

    drone::CommandRequest speed{
        drone::CommandType::set_speed,
        {drone::CommandTargetKind::single, 0, 0}, {.value = 3.0F}};
    REQUIRE(center.issue(speed, {}, 1, 0.2).has_value());
    center.tick(simulation, 0.2);
    center.tick(simulation, 0.22);
    monitor.update(simulation.state(), 0.22, 2, center.history());
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::gate_completed);
    REQUIRE(monitor.events().newest(0)->subject_kind ==
            drone::EventSubjectKind::drone);
    REQUIRE(monitor.events().newest(0)->subject_id == 0);

    drone::CommandRequest move{
        drone::CommandType::move_to, {}, {.x = 100.0F, .z = 8.0F}};
    REQUIRE(center.issue(move, {}, 1, 1.0).has_value());
    center.tick(simulation, 1.0);
    center.tick(simulation, 32.0);
    monitor.update(simulation.state(), 32.0, 2, center.history());
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::command_timeout);
}

TEST_CASE("R10 telemetry refresh reuses preallocated storage",
          "[r10][telemetry][allocation]") {
    auto state = telemetry_state(2000);
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.x[index] = static_cast<float>(index % 50U) * 4.0F;
        state.y[index] = static_cast<float>(index / 50U) * 4.0F;
    }
    drone::OperationsMonitor monitor(state.size());
    const std::deque<drone::CommandRecord> history;
    monitor.update(state, 0.0, 0, history);
    drone::test::begin_allocation_probe();
    monitor.update(state, 0.25, 0, history);
    const std::size_t allocations = drone::test::end_allocation_probe();
    REQUIRE(allocations == 0);
}

TEST_CASE("A4 sustained separation warnings cannot evict a crash", "[a4][events]") {
    drone::OperationsMonitor monitor(64);
    monitor.alerts_for_test().push(
        {0, 1.0, drone::OperationEventKind::crash,
         drone::EventSubjectKind::drone, 7, 1, 0.0F, {}});

    for (std::size_t i = 0; i < drone::BoundedEventLog::maximum_events * 2U; ++i) {
        monitor.events_for_test().push(
            {0, 2.0, drone::OperationEventKind::separation_warning,
             drone::EventSubjectKind::none, 0, 3, 1.2F, {}});
    }

    REQUIRE(monitor.alerts().size() == 1U);
    REQUIRE(monitor.alerts().newest(0)->kind == drone::OperationEventKind::crash);
}

TEST_CASE("A4 a sustained proximity emits one event, not a stream",
          "[a4][events]") {
    auto state = telemetry_state(64);
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.x[index] = static_cast<float>(index) * 20.0F;
        state.y[index] = 0.0F;
    }
    state.x[1] = state.x[0] + 0.5F;

    drone::OperationsMonitor monitor(state.size());
    double now = 0.0;
    for (int tick = 0; tick < 40; ++tick, now += 0.25) {
        monitor.update(state, now, 0, {});
    }
    REQUIRE(monitor.telemetry().separation_warning_pairs == 1U);
    REQUIRE(monitor.events().size() == 1U);
    REQUIRE(monitor.events().newest(0)->kind ==
            drone::OperationEventKind::separation_warning);

    // Leaving and re-entering the warning state is a new event: the log
    // records transitions, so a condition that clears and returns is visible.
    state.x[1] = state.x[0] + 20.0F;
    monitor.update(state, now, 0, {});
    now += 0.25;
    REQUIRE(monitor.telemetry().separation_warning_pairs == 0U);
    REQUIRE(monitor.events().size() == 1U);

    state.x[1] = state.x[0] + 0.5F;
    monitor.update(state, now, 0, {});
    REQUIRE(monitor.events().size() == 2U);
}

TEST_CASE("A4 crashes and command failures reach the alert lane", "[a4][events]") {
    auto state = telemetry_state(8);
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.x[index] = static_cast<float>(index) * 20.0F;
    }
    drone::OperationsMonitor monitor(state.size());
    monitor.update(state, 0.0, 0, {});
    REQUIRE(monitor.alerts().size() == 0U);

    state.crashed[3] = 1U;
    monitor.update(state, 0.25, 0, {});
    REQUIRE(monitor.alerts().size() == 1U);
    REQUIRE(monitor.alerts().newest(0)->kind == drone::OperationEventKind::crash);

    // A gate that completed is not an alert, and neither is a phase change.
    std::deque<drone::CommandRecord> history;
    drone::CommandRecord completed;
    completed.id = 1;
    completed.status = drone::CommandStatus::completed;
    history.push_back(completed);
    monitor.update(state, 0.5, 0, history);
    REQUIRE(monitor.alerts().size() == 1U);

    drone::CommandRecord failed;
    failed.id = 2;
    failed.status = drone::CommandStatus::failed;
    failed.failure = "target resolved to no drones";
    history.push_back(failed);
    monitor.update(state, 0.75, 0, history);
    REQUIRE(monitor.alerts().size() == 2U);
    REQUIRE(monitor.alerts().newest(0)->kind ==
            drone::OperationEventKind::command_failed);
}
