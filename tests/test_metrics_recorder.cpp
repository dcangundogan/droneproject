#include "control/metrics_recorder.hpp"
#include "control/operations_monitor.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>

namespace {

drone::MetricsRunIdentity identity(std::string run_id = "test-run") {
    return {std::move(run_id), 7U, "cpu", "grid", 3U, "showcase"};
}

drone::SwarmState state_of_three() {
    drone::SwarmState state;
    state.resize(3);
    state.x[0] = 0.0F;
    state.x[1] = 1.0F;
    state.x[2] = 3.0F;
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.z[index] = 1.0F;
        state.target_x[index] = state.x[index];
        state.target_z[index] = 1.0F;
        state.armed[index] = 1U;
    }
    return state;
}

drone::TelemetrySnapshot telemetry_for(const drone::SwarmState& state) {
    drone::TelemetrySnapshot telemetry;
    telemetry.total_count = state.size();
    telemetry.active_count = state.size();
    telemetry.center_x = (state.x[0] + state.x[1] + state.x[2]) / 3.0F;
    telemetry.center_z = 1.0F;
    telemetry.average_altitude = 1.0F;
    telemetry.minimum_separation = 1.0F;
    telemetry.minimum_separation_exact = true;
    return telemetry;
}

drone::ScenarioLifecycle active_lifecycle() {
    return {1U, 4U, false, false, 1.0F};
}

// A step whose own completion gate is not satisfied: the swarm wants to move
// and has not arrived. This is what a deadlock looks like.
drone::ScenarioLifecycle blocked_lifecycle() {
    auto lifecycle = active_lifecycle();
    lifecycle.gate_satisfied = false;
    return lifecycle;
}

}  // namespace

TEST_CASE("P2 metrics derive path crash contact and completion transitions", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_derivation.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 16U);
    auto state = state_of_three();
    auto telemetry = telemetry_for(state);

    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.0, 0.0));
    state.x[0] = 0.3F;
    state.x[1] = 0.8F;
    state.x[2] = 4.0F;
    state.crashed[2] = 1U;
    auto completed = active_lifecycle();
    completed.finished = true;
    telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, completed, 1.0, 1.0));

    REQUIRE(recorder.last_row().total_path_length == Catch::Approx(1.5));
    REQUIRE(recorder.last_row().mean_path_length == Catch::Approx(0.5));
    REQUIRE(recorder.last_row().cumulative_crashes == 1U);
    REQUIRE(recorder.last_row().cumulative_contacts == 1U);
    REQUIRE(recorder.last_row().completion_available);
    REQUIRE(recorder.last_row().completion_time == 1.0);

    REQUIRE(recorder.sample(telemetry, state, completed, 2.0, 2.0));
    REQUIRE(recorder.last_row().cumulative_contacts == 1U);
    state.x[1] = 2.0F;
    telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, completed, 3.0, 3.0));
    state.x[1] = 0.8F;
    telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, completed, 4.0, 4.0));
    REQUIRE(recorder.last_row().cumulative_contacts == 2U);
    REQUIRE(recorder.last_row().completion_time == 1.0);
    std::filesystem::remove(path);
}

TEST_CASE("P2 initial proximity establishes a contact baseline", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_contact_baseline.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 8U);
    auto state = state_of_three();
    state.x[1] = 0.5F;
    auto telemetry = telemetry_for(state);

    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.0, 0.0));
    REQUIRE(recorder.last_row().cumulative_contacts == 0U);

    state.x[1] = 1.0F;
    telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.25, 0.25));
    REQUIRE(recorder.last_row().cumulative_contacts == 0U);

    state.x[1] = 0.5F;
    telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.5, 0.5));
    REQUIRE(recorder.last_row().cumulative_contacts == 1U);
    std::filesystem::remove(path);
}

TEST_CASE("P2 completion time uses the exact lifecycle transition tick", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_completion_tick.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 1U);
    drone::SwarmState state;
    state.resize(1U);
    state.armed[0] = 1U;
    drone::TelemetrySnapshot telemetry;
    telemetry.active_count = 1U;
    telemetry.total_count = 1U;
    drone::ScenarioLifecycle lifecycle;
    lifecycle.finished = true;
    lifecycle.completion_time_available = true;
    lifecycle.completion_time = 7.52;

    REQUIRE(recorder.sample(telemetry, state, lifecycle, 7.75, 7.76));
    REQUIRE(recorder.last_row().completion_available);
    REQUIRE(recorder.last_row().completion_time == 7.52);
    std::filesystem::remove(path);
}

TEST_CASE("P2 deadlock requires five continuous simulated seconds", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_deadlock.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 16U);
    auto state = state_of_three();
    auto telemetry = telemetry_for(state);
    telemetry.average_formation_error = 2.0F;
    telemetry.average_speed = 0.0F;

    REQUIRE(recorder.sample(telemetry, state, blocked_lifecycle(), 0.0, 0.0));
    REQUIRE_FALSE(recorder.last_row().deadlock);
    REQUIRE(recorder.sample(telemetry, state, blocked_lifecycle(), 4.99, 4.99));
    REQUIRE_FALSE(recorder.last_row().deadlock);
    REQUIRE(recorder.sample(telemetry, state, blocked_lifecycle(), 5.0, 5.0));
    REQUIRE(recorder.last_row().deadlock);
    std::filesystem::remove(path);
}

TEST_CASE("P4 a satisfied gate is never a deadlock however long it holds",
          "[p4][metrics_recorder]") {
    // The Block 0 probe flagged deadlock at t = 9.5 s during takeoff, because
    // the detector compared average_formation_error against the step's
    // tolerance as a proxy for "not yet arrived". That proxy is the wrong
    // quantity for an altitude gate, so an intentional hover at the correct
    // altitude read as a deadlock. The gate itself is now the condition.
    const auto path = std::filesystem::path("p4_metrics_hover.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 16U);
    auto state = state_of_three();
    auto telemetry = telemetry_for(state);
    // Stationary, and far from its formation slots, but the step's own gate is
    // satisfied: this is a hold, not a deadlock.
    telemetry.average_formation_error = 50.0F;
    telemetry.average_speed = 0.0F;

    for (const double time : {0.0, 5.0, 20.0, 100.0}) {
        REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), time, time));
        REQUIRE_FALSE(recorder.last_row().deadlock);
    }
    std::filesystem::remove(path);
}

TEST_CASE("P4 the recorder reports how many steps reached their gate",
          "[p4][metrics_recorder]") {
    // A mission that ran its timeout out on every step is not a mission that
    // succeeded, so the gated-step count is recorded alongside the step count.
    const auto path = std::filesystem::path("p4_metrics_gated.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 16U);
    const auto state = state_of_three();
    const auto telemetry = telemetry_for(state);

    auto lifecycle = active_lifecycle();
    lifecycle.gated_steps = 3U;
    REQUIRE(recorder.sample(telemetry, state, lifecycle, 0.0, 0.0));
    REQUIRE(recorder.last_row().scenario_steps_gated == 3U);
    REQUIRE(recorder.last_row().scenario_step_count == 4U);
    std::filesystem::remove(path);
}

TEST_CASE("P2 metrics queue drops deterministically when full", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_saturation.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity(), 3U, 1U);
    const auto state = state_of_three();
    const auto telemetry = telemetry_for(state);
    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.0, 0.0));
    REQUIRE_FALSE(recorder.sample(telemetry, state, active_lifecycle(), 0.25, 0.25));
    REQUIRE(recorder.dropped() == 1U);
    REQUIRE(recorder.start());
    recorder.stop();
    REQUIRE(recorder.rows_written() == 1U);
    std::filesystem::remove(path);
}

TEST_CASE("P2 CSV is ordered and reports unavailable values literally", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_schema.csv");
    std::filesystem::remove(path);
    drone::MetricsRecorder recorder(path, identity("schema-run"), 3U, 4U);
    auto state = state_of_three();
    auto telemetry = telemetry_for(state);
    telemetry.minimum_separation = std::numeric_limits<float>::infinity();
    telemetry.minimum_separation_exact = false;
    auto looping = active_lifecycle();
    looping.looping = true;
    REQUIRE(recorder.sample(telemetry, state, looping, 0.0, 0.0));
    REQUIRE(recorder.sample(telemetry, state, looping, 0.25, 0.26));
    REQUIRE(recorder.start());
    recorder.stop();

    std::ifstream input(path, std::ios::binary);
    std::string header;
    std::string first;
    std::string second;
    REQUIRE(static_cast<bool>(std::getline(input, header)));
    REQUIRE(static_cast<bool>(std::getline(input, first)));
    REQUIRE(static_cast<bool>(std::getline(input, second)));
    REQUIRE(header.starts_with("schema_version,run_id,seed,backend"));
    REQUIRE(first.starts_with("p4-v1,schema-run,7,cpu,grid,3,showcase,0,"));
    REQUIRE(second.starts_with("p4-v1,schema-run,7,cpu,grid,3,showcase,0.25,0.26,"));
    REQUIRE(first.find("unavailable") != std::string::npos);
    input.close();
    std::filesystem::remove(path);
}

TEST_CASE("P2 writer open failures are retained without throwing", "[p2][metrics_recorder]") {
    drone::MetricsRecorder recorder(
        std::filesystem::path("missing-p2-directory") / "metrics.csv",
        identity(), 3U, 4U);
    REQUIRE_FALSE(recorder.start());
    REQUIRE_FALSE(recorder.error().empty());
}

TEST_CASE("P2 contact tracking supports a one-drone run", "[p2][metrics_recorder]") {
    const auto path = std::filesystem::path("p2_metrics_single.csv");
    std::filesystem::remove(path);
    auto single_identity = identity();
    single_identity.drone_count = 1U;
    drone::MetricsRecorder recorder(path, std::move(single_identity), 1U, 2U);
    drone::SwarmState state;
    state.resize(1);
    state.armed[0] = 1U;
    drone::TelemetrySnapshot telemetry;
    telemetry.total_count = 1U;
    telemetry.active_count = 1U;
    REQUIRE(recorder.sample(telemetry, state, active_lifecycle(), 0.0, 0.0));
    REQUIRE(recorder.last_row().cumulative_contacts == 0U);
    std::filesystem::remove(path);
}

TEST_CASE("P2 monitor and metrics producer allocate nothing after warmup", "[p2][metrics_recorder][allocation]") {
    const auto path = std::filesystem::path("p2_metrics_allocation.csv");
    std::filesystem::remove(path);
    auto state = state_of_three();
    drone::OperationsMonitor monitor(state.size());
    drone::MetricsRecorder recorder(path, identity(), state.size(), 8U);
    const std::deque<drone::CommandRecord> commands;
    REQUIRE(recorder.start());
    monitor.update(state, 0.0, 0, commands);
    REQUIRE(recorder.sample(
        monitor.telemetry(), state, active_lifecycle(), 0.0, 0.0));
    while (recorder.rows_written() != 1U) std::this_thread::yield();

    drone::test::begin_allocation_probe();
    monitor.update(state, 0.25, 0, commands);
    const bool accepted = recorder.sample(
        monitor.telemetry(), state, active_lifecycle(), 0.25, 0.25);
    const auto allocations = drone::test::end_allocation_probe();

    REQUIRE(accepted);
    REQUIRE(allocations == 0U);
    recorder.stop();
    std::filesystem::remove(path);
}
