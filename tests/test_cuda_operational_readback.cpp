#include "sim/simulation.hpp"

#include <cstddef>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

// Bounded spin. The readback must complete on its own; a test that waited
// forever would hide a copy that never lands.
bool wait_for_readback(drone::Simulation& simulation) {
    for (int spin = 0; spin < 1'000'000; ++spin) {
        if (simulation.state_readback_ready()) return true;
    }
    return false;
}

void require_identical(
    const drone::SwarmState& left, const drone::SwarmState& right) {
    REQUIRE(left.size() == right.size());
    for (std::size_t i = 0; i < left.size(); ++i) {
        REQUIRE(left.x[i] == right.x[i]);
        REQUIRE(left.y[i] == right.y[i]);
        REQUIRE(left.z[i] == right.z[i]);
        REQUIRE(left.vx[i] == right.vx[i]);
        REQUIRE(left.vy[i] == right.vy[i]);
        REQUIRE(left.vz[i] == right.vz[i]);
        REQUIRE(left.target_x[i] == right.target_x[i]);
        REQUIRE(left.target_y[i] == right.target_y[i]);
        REQUIRE(left.target_z[i] == right.target_z[i]);
        REQUIRE(left.roll[i] == right.roll[i]);
        REQUIRE(left.pitch[i] == right.pitch[i]);
        REQUIRE(left.yaw[i] == right.yaw[i]);
        REQUIRE(left.motor_0[i] == right.motor_0[i]);
        REQUIRE(left.motor_1[i] == right.motor_1[i]);
        REQUIRE(left.motor_2[i] == right.motor_2[i]);
        REQUIRE(left.motor_3[i] == right.motor_3[i]);
        REQUIRE(left.battery[i] == right.battery[i]);
        REQUIRE(left.health[i] == right.health[i]);
        REQUIRE(left.armed[i] == right.armed[i]);
        REQUIRE(left.crashed[i] == right.crashed[i]);
    }
}

}  // namespace

TEST_CASE("P3 readback completes asynchronously into a full snapshot",
          "[p3][cuda][readback]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::Simulation simulation(64U, drone::BackendKind::cuda);
    simulation.takeoff(6.0F);
    for (int tick = 0; tick < 10; ++tick) simulation.step();

    // Nothing has completed yet, so inspection has no snapshot to report.
    REQUIRE(simulation.latest_snapshot() == nullptr);
    REQUIRE_FALSE(simulation.state_readback_ready());

    simulation.begin_state_readback();
    // Starting a readback must not disturb the zero-copy render surface.
    REQUIRE(simulation.device_state().has_value());
    REQUIRE(simulation.device_state()->count == 64U);

    REQUIRE(wait_for_readback(simulation));
    const drone::SwarmState& snapshot = simulation.finish_state_readback();
    REQUIRE(simulation.latest_snapshot() == &snapshot);

    // No step ran in between, so the asynchronous snapshot and an explicit
    // synchronous download must agree exactly, field for field.
    require_identical(snapshot, simulation.synchronized_state());
}

TEST_CASE("P3 readback never overwrites the exposed snapshot",
          "[p3][cuda][readback]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::Simulation simulation(32U, drone::BackendKind::cuda);
    simulation.takeoff(6.0F);
    for (int tick = 0; tick < 5; ++tick) simulation.step();

    simulation.begin_state_readback();
    REQUIRE(wait_for_readback(simulation));
    const drone::SwarmState first = simulation.finish_state_readback();

    for (int tick = 0; tick < 25; ++tick) simulation.step();
    simulation.begin_state_readback();

    // A copy in flight writes into the other staging set. Until it is
    // consumed, inspection keeps reporting the snapshot it already published.
    const drone::SwarmState* published = simulation.latest_snapshot();
    REQUIRE(published != nullptr);
    require_identical(*published, first);

    REQUIRE(wait_for_readback(simulation));
    const drone::SwarmState& second = simulation.finish_state_readback();
    bool moved = false;
    for (std::size_t i = 0; i < second.size() && !moved; ++i) {
        moved = second.z[i] != first.z[i];
    }
    REQUIRE(moved);
}

TEST_CASE("P3 CPU readback trio resolves against resident state",
          "[p3][readback]") {
    drone::Simulation simulation(8U);
    simulation.takeoff(4.0F);
    simulation.step();

    // The CPU model keeps state on the host, so a snapshot is always current
    // and the trio never reports a pending copy.
    simulation.begin_state_readback();
    REQUIRE(simulation.state_readback_ready());
    REQUIRE(&simulation.finish_state_readback() == &simulation.state());
    REQUIRE(simulation.latest_snapshot() == &simulation.state());
}
