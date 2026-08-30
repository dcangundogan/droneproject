// P3 CPU/CUDA parity acceptance writer.
//
// Runs one architecture-listed (N, H) cell with a strict CPU reference and the
// CUDA backend in lockstep, samples the precommitted checkpoints, and writes an
// immutable `p3-parity-v1` raw CSV plus a run manifest. Every measured value is
// emitted beside the bound that judged it, so a row is evidence rather than a
// verdict. There is deliberately no option to change a tolerance.

#include "app/scenario.hpp"
#include "control/operations_monitor.hpp"
#include "core/parity_gate.hpp"
#include "sim/obstacles.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using drone::parity::ParityCheckpoint;
using drone::parity::ParityLedger;
using drone::parity::ParityOutcome;

// Fixed by the architecture record's horizon and early-stop plan. A cell that
// is not on this list is refused rather than silently run.
struct Cell {
    std::size_t drones;
    double horizon;
};
constexpr std::array<Cell, 4> permitted_cells{
    Cell{25U, 60.0}, Cell{100U, 60.0}, Cell{2000U, 10.0}, Cell{10000U, 2.0}};

// Architecture checkpoint schedule; those beyond the cell's horizon are
// skipped, and the final horizon is always sampled.
// H = 2 s is present because the early-stop plan feeds the N=10,000 forecast
// from that checkpoint; H = 10 s feeds the N=2,000 forecast.
constexpr std::array<double, 8> checkpoint_schedule{
    0.02, 0.10, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0};

struct Options {
    std::size_t drones = 0;
    double horizon = 0.0;
    std::uint64_t seed = 42U;
    std::string scenario = "none";
    std::filesystem::path csv;
    std::filesystem::path metadata;
};

[[noreturn]] void usage_error(const std::string& message) {
    throw std::invalid_argument(
        message +
        "\nusage: p3-parity-acceptance --drones N --horizon H --seed S"
        " --scenario NAME --csv PATH --metadata PATH"
        "\npermitted cells: 25x60s, 100x60s, 2000x10s, 10000x2s"
        "\ntolerances are fixed in docs/cuda-parity-architecture.md and cannot"
        " be overridden");
}

std::string require_value(int index, int argc, const char* const* argv) {
    if (index + 1 >= argc) usage_error(std::string("missing value for ") + argv[index]);
    return argv[index + 1];
}

Options parse(int argc, const char* const* argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--drones") {
            options.drones = std::stoull(require_value(i, argc, argv));
            ++i;
        } else if (argument == "--horizon") {
            options.horizon = std::stod(require_value(i, argc, argv));
            ++i;
        } else if (argument == "--seed") {
            options.seed = std::stoull(require_value(i, argc, argv));
            ++i;
        } else if (argument == "--scenario") {
            options.scenario = require_value(i, argc, argv);
            ++i;
        } else if (argument == "--csv") {
            options.csv = require_value(i, argc, argv);
            ++i;
        } else if (argument == "--metadata") {
            options.metadata = require_value(i, argc, argv);
            ++i;
        } else {
            usage_error("unknown option " + argument);
        }
    }
    if (options.csv.empty() || options.metadata.empty()) {
        usage_error("--csv and --metadata are required");
    }
    if (!drone::ScenarioRunner::valid_name(options.scenario)) {
        usage_error("--scenario must be one of: " +
                    std::string(drone::ScenarioRunner::names()));
    }
    const bool permitted = std::any_of(
        permitted_cells.begin(), permitted_cells.end(), [&](const Cell& cell) {
            return cell.drones == options.drones &&
                std::abs(cell.horizon - options.horizon) < 1.0e-9;
        });
    if (!permitted) {
        usage_error("(drones, horizon) is not an architecture-listed cell");
    }
    return options;
}

std::vector<drone::Obstacle> acceptance_obstacles() {
    std::vector<drone::Obstacle> obstacles{
        drone::Obstacle::sphere({40.0F, 40.0F, 6.0F}, 3.0F),
        drone::Obstacle::sphere({-25.0F, 10.0F, 5.0F}, 2.0F),
    };
    drone::normalize_obstacles(obstacles);
    return obstacles;
}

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

// Telemetry parity. The aggregates are recomputed from each side's own state
// by the same monitor, so a difference means the states differ, not that the
// two runs kept different books.
void compare_telemetry(
    const drone::TelemetrySnapshot& reference,
    const drone::TelemetrySnapshot& candidate,
    ParityCheckpoint& checkpoint) noexcept {
    const auto gap = [](double left, double right) {
        return std::abs(left - right);
    };
    checkpoint.telemetry_centre_max = std::max({
        gap(reference.center_x, candidate.center_x),
        gap(reference.center_y, candidate.center_y),
        gap(reference.center_z, candidate.center_z),
        gap(reference.average_altitude, candidate.average_altitude)});
    checkpoint.telemetry_speed_max =
        gap(reference.average_speed, candidate.average_speed);
    checkpoint.telemetry_composed_max = std::max({
        gap(reference.swarm_radius, candidate.swarm_radius),
        gap(reference.average_formation_error,
            candidate.average_formation_error)});
    // Minimum separation is only comparable when both sides report it exact.
    if (reference.minimum_separation_exact &&
        candidate.minimum_separation_exact) {
        checkpoint.telemetry_composed_max = std::max(
            checkpoint.telemetry_composed_max,
            gap(reference.minimum_separation, candidate.minimum_separation));
    }
    checkpoint.telemetry_count_mismatches =
        (reference.total_count != candidate.total_count ? 1U : 0U) +
        (reference.active_count != candidate.active_count ? 1U : 0U) +
        (reference.separation_warning_pairs !=
             candidate.separation_warning_pairs ? 1U : 0U) +
        (reference.minimum_separation_exact !=
             candidate.minimum_separation_exact ? 1U : 0U);
}

std::vector<double> checkpoints_for(double horizon) {
    std::vector<double> horizons;
    for (const double candidate : checkpoint_schedule) {
        if (candidate < horizon - 1.0e-9) horizons.push_back(candidate);
    }
    horizons.push_back(horizon);
    return horizons;
}

std::string run_command(const std::string& command) {
#if defined(_WIN32)
    FILE* pipe = _popen(command.c_str(), "r");
#else
    FILE* pipe = popen(command.c_str(), "r");
#endif
    if (pipe == nullptr) return "unavailable";
    std::string output;
    std::array<char, 512> buffer{};
    while (std::fgets(buffer.data(), static_cast<int>(buffer.size()), pipe)) {
        output.append(buffer.data());
    }
#if defined(_WIN32)
    const int result = _pclose(pipe);
#else
    const int result = pclose(pipe);
#endif
    if (result != 0) return "unavailable";
    while (!output.empty() &&
           (output.back() == '\n' || output.back() == '\r')) {
        output.pop_back();
    }
    return output;
}

std::string json_escape(const std::string& value) {
    std::string escaped;
    for (const char character : value) {
        switch (character) {
        case '"': escaped += "\\\""; break;
        case '\\': escaped += "\\\\"; break;
        case '\n': escaped += "\\n"; break;
        case '\r': escaped += "\\r"; break;
        case '\t': escaped += "\\t"; break;
        default: escaped += character; break;
        }
    }
    return escaped;
}

std::string utc_now() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t value = std::chrono::system_clock::to_time_t(now);
    std::tm utc{};
#if defined(_WIN32)
    gmtime_s(&utc, &value);
#else
    gmtime_r(&value, &utc);
#endif
    std::ostringstream stamp;
    stamp << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
    return stamp.str();
}

double ratio(double measured, double bound) {
    return bound > 0.0 ? measured / bound : 0.0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse(argc, argv);
        std::string command_line;
        for (int i = 0; i < argc; ++i) {
            if (i != 0) command_line += ' ';
            command_line += argv[i];
        }

        const auto obstacles = acceptance_obstacles();
        drone::Simulation cpu(
            options.drones, drone::BackendKind::cpu_parallel,
            drone::NeighborSearch::spatial_grid, options.seed);
        drone::Simulation cuda(
            options.drones, drone::BackendKind::cuda,
            drone::NeighborSearch::spatial_grid, options.seed);
        cpu.set_obstacles(obstacles);
        cuda.set_obstacles(obstacles);
        drone::ScenarioRunner cpu_scenario(cpu, options.scenario, false);
        drone::ScenarioRunner cuda_scenario(cuda, options.scenario, false);

        drone::OperationsMonitor cpu_monitor(options.drones);
        drone::OperationsMonitor cuda_monitor(options.drones);
        const std::deque<drone::CommandRecord> no_commands;

        const auto horizons = checkpoints_for(options.horizon);
        ParityLedger ledger;
        std::vector<ParityCheckpoint> rows;
        std::vector<ParityOutcome> outcomes;
        double cpu_seconds = 0.0;
        double cuda_seconds = 0.0;
        std::size_t next = 0;
        double time = 0.0;

        const auto sample = [&]() {
            while (next < horizons.size() && time + 1.0e-9 >= horizons[next]) {
                const drone::SwarmState cuda_state = cuda.synchronized_state();
                auto checkpoint = drone::parity::compare_states(
                    horizons[next], cpu.state(), cuda_state);
                drone::parity::apply_guard_bands(
                    measure_geometry(cpu.state(), obstacles), checkpoint);
                cpu_monitor.update(
                    cpu.state(), horizons[next],
                    static_cast<int>(cpu.transition_phase()), no_commands);
                cuda_monitor.update(
                    cuda_state, horizons[next],
                    static_cast<int>(cuda.transition_phase()), no_commands);
                compare_telemetry(
                    cpu_monitor.telemetry(), cuda_monitor.telemetry(),
                    checkpoint);
                if (cpu_scenario.step_index() != cuda_scenario.step_index() ||
                    cpu.transition_phase() != cuda.transition_phase()) {
                    ++checkpoint.lifecycle_mismatches;
                }
                outcomes.push_back(ledger.classify(checkpoint));
                rows.push_back(checkpoint);
                ++next;
            }
        };

        sample();
        while (time + 1.0e-9 < options.horizon) {
            auto start = std::chrono::steady_clock::now();
            cpu_scenario.tick();
            cpu.step();
            auto middle = std::chrono::steady_clock::now();
            cuda_scenario.tick();
            cuda.step();
            const auto end = std::chrono::steady_clock::now();
            cpu_seconds += std::chrono::duration<double>(middle - start).count();
            cuda_seconds += std::chrono::duration<double>(end - middle).count();
            time += 0.02;
            sample();
        }

        if (!options.csv.parent_path().empty()) {
            std::filesystem::create_directories(options.csv.parent_path());
        }
        std::ofstream csv(options.csv, std::ios::binary | std::ios::trunc);
        if (!csv) throw std::runtime_error("could not open the raw CSV for writing");
        csv << "schema_version,drones,seed,scenario,horizon_seconds,"
               "position_rms,position_rms_bound,position_rms_ratio,"
               "position_max,position_max_bound,position_max_ratio,"
               "velocity_max,target_max,attitude_max,motor_max,battery_max,"
               "telemetry_centre_max,telemetry_speed_max,telemetry_composed_max,"
               "armed_mismatches,crashed_mismatches,lifecycle_mismatches,"
               "telemetry_count_mismatches,pair_margin,sdf_margin,"
               "crash_pair_within_margin,obstacle_sdf_within_margin,"
               "warning_pair_within_margin,separation_exact_within_margin,"
               "crash_ambiguity_latched,cpu_wall_seconds,cuda_wall_seconds,"
               "outcome\n";
        csv << std::setprecision(17);
        ParityLedger replay;
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            const bool latched = replay.classify(row) != ParityOutcome::pass &&
                replay.crash_ambiguity_latched();
            csv << "p3-parity-v1," << options.drones << ',' << options.seed
                << ',' << options.scenario << ',' << row.horizon << ','
                << row.position_rms << ','
                << drone::parity::position_rms_bound(row.horizon) << ','
                << ratio(row.position_rms,
                         drone::parity::position_rms_bound(row.horizon)) << ','
                << row.position_max << ','
                << drone::parity::position_max_bound(row.horizon) << ','
                << ratio(row.position_max,
                         drone::parity::position_max_bound(row.horizon)) << ','
                << row.velocity_max << ',' << row.target_max << ','
                << row.attitude_max << ',' << row.motor_max << ','
                << row.battery_max << ',' << row.telemetry_centre_max << ','
                << row.telemetry_speed_max << ',' << row.telemetry_composed_max
                << ',' << row.armed_mismatches << ',' << row.crashed_mismatches
                << ',' << row.lifecycle_mismatches << ','
                << row.telemetry_count_mismatches << ','
                << drone::parity::pair_margin(row.horizon) << ','
                << drone::parity::sdf_margin(row.horizon) << ','
                << (row.crash_pair_within_margin ? 1 : 0) << ','
                << (row.obstacle_sdf_within_margin ? 1 : 0) << ','
                << (row.warning_pair_within_margin ? 1 : 0) << ','
                << (row.separation_exact_within_margin ? 1 : 0) << ','
                << (latched ? 1 : 0) << ',' << cpu_seconds << ','
                << cuda_seconds << ','
                << drone::parity::outcome_name(outcomes[i]) << '\n';
        }
        csv.close();

        const std::string outcome = drone::parity::outcome_name(ledger.outcome());
        std::ofstream manifest(
            options.metadata, std::ios::binary | std::ios::trunc);
        if (!manifest) throw std::runtime_error("could not open the manifest");
        manifest << "{\n"
                 << "  \"schema\": \"p3-parity-metadata-v1\",\n"
                 << "  \"command_line\": \"" << json_escape(command_line) << "\",\n"
                 << "  \"utc_start\": \"" << utc_now() << "\",\n"
                 << "  \"git_commit\": \""
                 << json_escape(run_command("git rev-parse HEAD")) << "\",\n"
                 << "  \"git_status\": \""
                 << json_escape(run_command("git status --short")) << "\",\n"
                 << "  \"os\": \"" << DRONE_SYSTEM_NAME " " DRONE_SYSTEM_VERSION
                 << "\",\n"
                 << "  \"compiler\": \"" << DRONE_COMPILER_ID " "
                 DRONE_COMPILER_VERSION << "\",\n"
                 << "  \"cmake_version\": \"" << DRONE_CMAKE_VERSION << "\",\n"
                 << "  \"preset\": \"" << DRONE_BUILD_PRESET << "\",\n"
                 << "  \"build_type\": \"" << DRONE_BUILD_TYPE << "\",\n"
                 << "  \"cpu_reference_fp_flags\": \"/fp:strict\",\n"
                 << "  \"cuda_kernel_fp_flags\": "
                    "\"--fmad=false --prec-div=true --prec-sqrt=true\",\n"
                 << "  \"drones\": " << options.drones << ",\n"
                 << "  \"horizon_seconds\": " << options.horizon << ",\n"
                 << "  \"seed\": " << options.seed << ",\n"
                 << "  \"scenario\": \"" << options.scenario << "\",\n"
                 << "  \"raw_csv_path\": \""
                 << json_escape(options.csv.generic_string()) << "\",\n"
                 << "  \"raw_csv_schema\": \"p3-parity-v1\",\n"
                 << "  \"checkpoint_count\": " << rows.size() << ",\n"
                 << "  \"admissible_checkpoints\": "
                 << ledger.admissible_checkpoints() << ",\n"
                 << "  \"crash_ambiguity_latched\": "
                 << (ledger.crash_ambiguity_latched() ? "true" : "false") << ",\n"
                 << "  \"cpu_wall_seconds\": " << cpu_seconds << ",\n"
                 << "  \"cuda_wall_seconds\": " << cuda_seconds << ",\n"
                 << "  \"outcome\": \"" << outcome << "\"\n"
                 << "}\n";
        manifest.close();

        std::cout << "p3-parity " << options.drones << " drones, H="
                  << options.horizon << " s, " << rows.size()
                  << " checkpoints, outcome=" << outcome << '\n';
        // Only a clean pass is a GO. Ambiguity is reported, never rounded up.
        return ledger.outcome() == ParityOutcome::pass ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "p3-parity-acceptance: " << error.what() << '\n';
        return 2;
    }
}
