#include "control/command_center.hpp"
#include "core/parity_gate.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

using drone::parity::ParityCheckpoint;
using drone::parity::ParityLedger;
using drone::parity::ParityOutcome;

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

// One fixed command script, issued identically to both backends before the
// first tick so neither can acquire a different command history.
std::vector<drone::CommandRequest> parity_script() {
    return {
        {drone::CommandType::takeoff, {}, {0.0F, 0.0F, 6.0F, 0.0F}},
        {drone::CommandType::set_speed, {}, {0.0F, 0.0F, 0.0F, 4.0F}},
        {drone::CommandType::move_to, {}, {20.0F, 20.0F, 6.0F, 0.0F}},
    };
}

std::vector<drone::Obstacle> parity_obstacles() {
    std::vector<drone::Obstacle> obstacles{
        drone::Obstacle::sphere({40.0F, 40.0F, 6.0F}, 3.0F),
        drone::Obstacle::sphere({-25.0F, 10.0F, 5.0F}, 2.0F),
    };
    drone::normalize_obstacles(obstacles);
    return obstacles;
}

// Distances from the reference state to each guarded threshold. Measured on
// the CPU reference only, so the guard does not depend on the value under test.
drone::parity::GuardGeometry measure_geometry(
    const drone::SwarmState& state,
    const std::vector<drone::Obstacle>& obstacles) {
    drone::parity::GuardGeometry geometry;
    const auto note = [](double& worst, double gap) {
        worst = std::min(worst, std::abs(gap));
    };
    for (std::size_t i = 0; i < state.size(); ++i) {
        if (state.crashed[i] != 0U) continue;
        for (std::size_t j = i + 1U; j < state.size(); ++j) {
            if (state.crashed[j] != 0U) continue;
            const double dx = state.x[i] - state.x[j];
            const double dy = state.y[i] - state.y[j];
            const double dz = state.z[i] - state.z[j];
            const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            note(geometry.closest_gap_to_crash,
                 distance - drone::parity::crash_pair_distance_metres);
            note(geometry.closest_gap_to_warning,
                 distance - drone::parity::separation_warning_distance_metres);
            note(geometry.closest_gap_to_exact_separation,
                 distance - drone::parity::separation_exact_distance_metres);
        }
        const drone::Vec3 position{state.x[i], state.y[i], state.z[i]};
        for (const auto& obstacle : obstacles) {
            note(geometry.closest_abs_obstacle_sdf,
                 drone::sample_sdf(obstacle, position).distance);
        }
    }
    return geometry;
}

std::string describe(const ParityCheckpoint& checkpoint, ParityOutcome outcome) {
    std::ostringstream report;
    report.precision(12);
    report << "H=" << checkpoint.horizon
           << " outcome=" << drone::parity::outcome_name(outcome)
           << " rms=" << checkpoint.position_rms
           << "/" << drone::parity::position_rms_bound(checkpoint.horizon)
           << " max=" << checkpoint.position_max
           << "/" << drone::parity::position_max_bound(checkpoint.horizon)
           << " vel=" << checkpoint.velocity_max
           << " target=" << checkpoint.target_max
           << " attitude=" << checkpoint.attitude_max
           << " motor=" << checkpoint.motor_max
           << " battery=" << checkpoint.battery_max
           << " armed_mismatch=" << checkpoint.armed_mismatches
           << " crashed_mismatch=" << checkpoint.crashed_mismatches
           << " lifecycle_mismatch=" << checkpoint.lifecycle_mismatches
           << " crash_band=" << checkpoint.crash_pair_within_margin
           << " sdf_band=" << checkpoint.obstacle_sdf_within_margin
           << " warning_band=" << checkpoint.warning_pair_within_margin
           << " exact_band=" << checkpoint.separation_exact_within_margin;
    return report.str();
}

struct ParityRun {
    ParityLedger ledger;
    std::vector<ParityCheckpoint> checkpoints;
    std::vector<ParityOutcome> outcomes;
};

// Drives both backends in lockstep and samples at the requested horizons.
ParityRun run_parity(std::size_t drones, const std::vector<double>& horizons) {
    const auto obstacles = parity_obstacles();
    drone::Simulation cpu(drones, drone::BackendKind::cpu_parallel);
    drone::Simulation cuda(drones, drone::BackendKind::cuda);
    cpu.set_obstacles(obstacles);
    cuda.set_obstacles(obstacles);

    drone::CommandCenter cpu_commands;
    drone::CommandCenter cuda_commands;
    const std::vector<std::size_t> selection;
    for (const auto& request : parity_script()) {
        (void)cpu_commands.issue(request, selection, drones, 0.0);
        (void)cuda_commands.issue(request, selection, drones, 0.0);
    }

    ParityRun run;
    std::size_t next = 0;
    double time = 0.0;
    const double last = horizons.empty() ? 0.0 : horizons.back();
    const auto sample = [&]() {
        if (next >= horizons.size()) return;
        if (time + 1.0e-9 < horizons[next]) return;
        auto checkpoint = drone::parity::compare_states(
            horizons[next], cpu.state(), cuda.synchronized_state());
        drone::parity::apply_guard_bands(
            measure_geometry(cpu.state(), obstacles), checkpoint);
        run.outcomes.push_back(run.ledger.classify(checkpoint));
        run.checkpoints.push_back(checkpoint);
        ++next;
    };

    sample();
    while (time + 1.0e-9 < last) {
        cpu_commands.tick(cpu, time);
        cpu.step();
        cuda_commands.tick(cuda, time);
        cuda.step();
        time += 0.02;
        sample();
    }
    return run;
}

}  // namespace

TEST_CASE("P3 end-to-end N=25 parity holds at every sampled horizon",
          "[p3][cuda][end-to-end]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    const auto run = run_parity(25U, {0.02, 0.10, 1.0});
    REQUIRE(run.checkpoints.size() == 3);

    // Every measured value is reported whether or not the gate holds, so a
    // failure carries its own evidence instead of only a boolean.
    for (std::size_t i = 0; i < run.checkpoints.size(); ++i) {
        UNSCOPED_INFO(describe(run.checkpoints[i], run.outcomes[i]));
    }
    for (const auto outcome : run.outcomes) {
        REQUIRE(outcome == ParityOutcome::pass);
    }
    REQUIRE(run.ledger.outcome() == ParityOutcome::pass);
    REQUIRE(run.ledger.admissible_checkpoints() == 3);
}

TEST_CASE("P3 end-to-end gate rejects an injected divergence",
          "[p3][cuda][end-to-end]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    auto run = run_parity(25U, {0.02, 1.0});
    REQUIRE(run.ledger.outcome() == ParityOutcome::pass);

    // Injecting a divergence one millimetre past the H=1 s maximum bound must
    // fail: a passing run is not an artefact of a bound that cannot be reached.
    ParityLedger injected;
    auto perturbed = run.checkpoints.back();
    perturbed.position_max =
        drone::parity::position_max_bound(perturbed.horizon) + 0.001;
    REQUIRE(injected.classify(perturbed) == ParityOutcome::fail);
    REQUIRE(injected.outcome() == ParityOutcome::fail);

    // A single flipped discrete byte fails too, with no tolerance available.
    ParityLedger discrete;
    auto flipped = run.checkpoints.back();
    flipped.crashed_mismatches = 1;
    REQUIRE(discrete.classify(flipped) == ParityOutcome::fail);
}
