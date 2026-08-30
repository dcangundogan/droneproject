#include "app/scenario.hpp"
#include "control/command_center.hpp"
#include "sim/simulation.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

// The Task 7 lifecycle sequence. Every request targets the whole swarm so the
// affected count is a pure function of the resolved command, not of a
// backend-specific selection.
std::vector<drone::CommandRequest> lifecycle_requests() {
    std::vector<drone::CommandRequest> requests;
    requests.push_back({drone::CommandType::takeoff, {}, {0.0F, 0.0F, 6.0F, 0.0F}});
    requests.push_back({drone::CommandType::set_speed, {}, {0.0F, 0.0F, 0.0F, 4.0F}});
    requests.push_back({drone::CommandType::move_to, {}, {20.0F, 20.0F, 6.0F, 0.0F}});
    requests.push_back(
        {drone::CommandType::formation_circle, {}, {0.0F, 0.0F, 0.0F, 8.0F}});
    requests.push_back({drone::CommandType::return_home, {}, {}});
    requests.push_back({drone::CommandType::land, {}, {}});
    return requests;
}

struct LifecycleTrace {
    std::vector<std::uint64_t> issued_ids;
    std::vector<int> transition_phase_per_tick;
    std::vector<std::size_t> pending_per_tick;
    std::vector<std::uint64_t> record_ids;
    std::vector<int> record_status;
    std::vector<std::size_t> record_affected;
    std::vector<std::string> record_failure;
};

LifecycleTrace run_lifecycle(drone::BackendKind backend, std::size_t drones,
                             std::size_t ticks) {
    drone::Simulation simulation(drones, backend);
    drone::CommandCenter center;
    const std::vector<std::size_t> selection;
    LifecycleTrace trace;
    double time = 0.0;

    const auto requests = lifecycle_requests();
    for (const auto& request : requests) {
        const auto id = center.issue(request, selection, drones, time);
        REQUIRE(id.has_value());
        trace.issued_ids.push_back(*id);
    }

    for (std::size_t tick = 0; tick < ticks; ++tick) {
        center.tick(simulation, time);
        simulation.step();
        time += 0.02;
        trace.transition_phase_per_tick.push_back(
            static_cast<int>(simulation.transition_phase()));
        trace.pending_per_tick.push_back(center.pending_count());
    }

    for (const auto& record : center.history()) {
        trace.record_ids.push_back(record.id);
        trace.record_status.push_back(static_cast<int>(record.status));
        trace.record_affected.push_back(record.affected_count);
        trace.record_failure.push_back(record.failure);
    }
    return trace;
}

}  // namespace

TEST_CASE("P3 command lifecycle matches between CPU and CUDA",
          "[p3][cuda][command][parity]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    constexpr std::size_t drones = 25U;
    constexpr std::size_t ticks = 200U;

    const auto cpu = run_lifecycle(drone::BackendKind::cpu_parallel, drones, ticks);
    const auto cuda = run_lifecycle(drone::BackendKind::cuda, drones, ticks);

    REQUIRE(cpu.issued_ids == cuda.issued_ids);
    REQUIRE(cpu.transition_phase_per_tick == cuda.transition_phase_per_tick);
    REQUIRE(cpu.pending_per_tick == cuda.pending_per_tick);
    REQUIRE(cpu.record_ids == cuda.record_ids);
    REQUIRE(cpu.record_status == cuda.record_status);
    REQUIRE(cpu.record_affected == cuda.record_affected);
    REQUIRE(cpu.record_failure == cuda.record_failure);
}

TEST_CASE("P3 scripted scenario progression matches between CPU and CUDA",
          "[p3][cuda][scenario][parity]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    constexpr std::size_t drones = 25U;
    constexpr std::size_t ticks = 400U;

    const auto run = [](drone::BackendKind backend) {
        drone::Simulation simulation(drones, backend);
        drone::ScenarioRunner runner(simulation, "patrol", false);
        std::vector<std::size_t> steps;
        std::vector<int> phases;
        for (std::size_t tick = 0; tick < ticks; ++tick) {
            runner.tick();
            simulation.step();
            steps.push_back(runner.step_index());
            phases.push_back(static_cast<int>(simulation.transition_phase()));
        }
        return std::tuple{steps, phases, runner.finished(),
                          runner.completion_time_available()};
    };

    REQUIRE(run(drone::BackendKind::cpu_parallel) ==
            run(drone::BackendKind::cuda));
}
