#include "app/experiment.hpp"
#include "app/options.hpp"
#include "app/run_metadata.hpp"
#include "app/scenario.hpp"
#include "control/metrics_recorder.hpp"
#include "control/operations_monitor.hpp"
#include "core/backend.hpp"
#include "core/config.hpp"
#include "net/frame_recorder.hpp"
#include "net/unified_websocket_server.hpp"
#include "render/environment/pack.hpp"
#include "sim/simulation.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
std::atomic_bool stop_requested = false;
void request_stop(int) { stop_requested.store(true); }

drone::BackendKind select_backend(const drone::RunnerOptions& options) {
    if (options.backend == drone::BackendSelection::cpu) return drone::BackendKind::cpu_parallel;
    if (options.backend == drone::BackendSelection::gpu) return drone::BackendKind::cuda;
    return drone::pick_backend(options.drones, drone::cuda_runtime_available());
}

std::string experiment_run_id(
    const drone::RunnerOptions& options, drone::BackendKind backend) {
    return std::string("backend-") +
        (backend == drone::BackendKind::cuda ? "cuda" : "cpu") +
        "_n-" + std::to_string(options.drones) + "_scenario-" + options.scenario +
        "_seed-" + std::to_string(options.seed);
}

drone::ScenarioLifecycle lifecycle_of(const drone::ScenarioRunner& scenario) {
    return {
        scenario.step_index(), scenario.step_count(), scenario.finished(),
        scenario.looping(), scenario.completion_tolerance(),
        scenario.completion_time_available(), scenario.completion_time()
    };
}
}  // namespace

int main(int argc, const char* const* argv) {
    try {
        const auto options = drone::parse_options(argc, argv);
        if (options.show_help) {
            std::cout << drone::runner_usage();
            return 0;
        }
        if (!drone::ScenarioRunner::valid_name(options.scenario)) {
            throw std::invalid_argument("--scenario must be one of: " +
                std::string(drone::ScenarioRunner::names()));
        }

        const auto backend_kind = select_backend(options);
        const bool scripted = options.scenario != "none";
        if (scripted && backend_kind == drone::BackendKind::cuda) {
            throw std::invalid_argument(
                "scripted scenarios require --backend cpu until the full flight controller is CUDA-backed"
            );
        }
        const double tick_seconds = drone::tick_seconds_for(backend_kind);
        const std::uint64_t tick_target =
            drone::tick_count_for_duration(options.duration, tick_seconds);

        const auto environment = drone::render::load_environment_pack(
            std::filesystem::path(DRONE_ASSET_DIR) / "environments/default");
        drone::net::UnifiedWebSocketServer publisher(
            "0.0.0.0", options.websocket_port, 0.02, options.drones
        );
        publisher.set_scenario(options.scenario);
        std::unique_ptr<drone::net::FrameRecorder> frame_recorder;
        if (options.recording) {
            frame_recorder = std::make_unique<drone::net::FrameRecorder>(*options.recording);
            frame_recorder->start();
            publisher.add_tap([&frame_recorder](std::string_view line) {
                frame_recorder->on_line(line);
            });
        }
        const double epoch = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        publisher.set_obstacles(environment.obstacle_placements, 1, epoch);
        if (options.websocket) publisher.start();

        std::unique_ptr<drone::MetricsRecorder> metrics;
        std::optional<drone::RunMetadata> metadata;
        std::filesystem::path metadata_path;
        if (options.metrics) {
            const std::string run_id = experiment_run_id(options, backend_kind);
            drone::MetricsRunIdentity identity{
                run_id, options.seed,
                backend_kind == drone::BackendKind::cuda ? "cuda" : "cpu",
                options.neighbor_search == drone::NeighborSearch::spatial_grid
                    ? "grid" : "all-pairs",
                options.drones, options.scenario
            };
            metadata = drone::collect_run_metadata(
                options, backend_kind, argc, argv, *options.metrics);
            metadata->run_id = run_id;
            metadata_path = options.metadata
                ? *options.metadata : drone::default_metadata_path(*options.metrics);
            metrics = std::make_unique<drone::MetricsRecorder>(
                *options.metrics, std::move(identity), options.drones);
            if (!metrics->start()) {
                metadata->run_status = "failed";
                drone::write_run_metadata(metadata_path, *metadata);
                throw std::runtime_error(std::string(metrics->error()));
            }
        }

        std::cout << "paralleldrone native | backend=" << drone::backend_name(backend_kind)
                  << " drones=" << options.drones
                  << " search=" << (options.neighbor_search == drone::NeighborSearch::spatial_grid ? "grid" : "all-pairs")
                  << " ws=" << (options.websocket ? std::to_string(options.websocket_port) : "off") << '\n';
        std::signal(SIGINT, request_stop);
        auto next_publish = std::chrono::steady_clock::now();
        double sim_time = 0.0;
        double last_sample_time = -1.0;
        double next_sample_time = 0.0;
        std::uint64_t completed_ticks = 0;
        std::string backend_failure;
        const std::deque<drone::CommandRecord> no_commands;

        if (scripted || backend_kind == drone::BackendKind::cpu_parallel) {
            drone::Simulation simulation(
                options.drones, options.neighbor_search, options.seed);
            simulation.set_obstacles(environment.obstacle_placements);
            simulation.reset();
            drone::ScenarioRunner scenario(
                simulation, options.scenario, options.scenario_loop);
            if (scripted) scenario.tick();
            else simulation.takeoff(environment.spawn.default_altitude);
            std::optional<drone::OperationsMonitor> operations;
            if (metrics) operations.emplace(options.drones);

            const auto record_sample = [&](double sample_time, double state_time) {
                if (!metrics) return;
                operations->update(
                    simulation.state(), state_time,
                    static_cast<int>(simulation.transition_phase()), no_commands);
                (void)metrics->sample(
                    operations->telemetry(), simulation.state(), lifecycle_of(scenario),
                    sample_time, state_time);
                last_sample_time = sample_time;
            };
            record_sample(0.0, 0.0);
            next_sample_time = options.metrics_period;

            while (!stop_requested.load() &&
                   (tick_target == 0U || completed_ticks < tick_target)) {
                scenario.tick();
                simulation.step();
                ++completed_ticks;
                sim_time = static_cast<double>(completed_ticks) * tick_seconds;
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_publish) {
                    publisher.broadcast_state(simulation.state(), sim_time);
                    next_publish = now + std::chrono::milliseconds(34);
                }
                while (metrics && next_sample_time <= sim_time + 1.0e-12) {
                    record_sample(next_sample_time, sim_time);
                    next_sample_time += options.metrics_period;
                }
            }
            if (metrics && std::abs(last_sample_time - sim_time) > 1.0e-12) {
                record_sample(sim_time, sim_time);
            }
        } else {
            drone::SimulationConfig config;
            config.num_drones = options.drones;
            config.benchmark_seed = options.seed;
            auto backend = drone::make_backend(
                backend_kind, config, options.neighbor_search);
            std::optional<drone::OperationsMonitor> operations;
            if (metrics) operations.emplace(options.drones);
            const drone::ScenarioLifecycle lifecycle{
                0U, 0U, false, options.scenario_loop, 0.0F};

            const auto record_sample = [&](double sample_time, double state_time) {
                if (!metrics) return;
                const auto& state = backend->read_state();
                if (!backend->healthy()) {
                    backend_failure = backend->error();
                    return;
                }
                operations->update(state, state_time, 0, no_commands);
                (void)metrics->sample(
                    operations->telemetry(), state, lifecycle, sample_time, state_time);
                last_sample_time = sample_time;
            };
            record_sample(0.0, 0.0);
            next_sample_time = options.metrics_period;

            while (!stop_requested.load() && backend_failure.empty() &&
                   (tick_target == 0U || completed_ticks < tick_target)) {
                backend->build_neighbors();
                backend->compute_control(static_cast<float>(tick_seconds));
                backend->integrate(static_cast<float>(tick_seconds));
                ++completed_ticks;
                sim_time = static_cast<double>(completed_ticks) * tick_seconds;
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_publish) {
                    const auto& state = backend->read_state();
                    if (!backend->healthy()) backend_failure = backend->error();
                    else publisher.broadcast_state(state, sim_time);
                    next_publish = now + std::chrono::milliseconds(34);
                }
                while (metrics && next_sample_time <= sim_time + 1.0e-12) {
                    record_sample(next_sample_time, sim_time);
                    next_sample_time += options.metrics_period;
                }
            }
            if (metrics && backend_failure.empty() &&
                std::abs(last_sample_time - sim_time) > 1.0e-12) {
                record_sample(sim_time, sim_time);
            }
        }

        publisher.stop();
        if (frame_recorder) frame_recorder->stop();
        if (metrics) metrics->stop();

        const bool duration_reached = drone::experiment_duration_reached(
            tick_target, completed_ticks);

        if (metadata) {
            metadata->final_simulated_time = sim_time;
            metadata->row_count = metrics->rows_written();
            metadata->dropped_count = metrics->dropped();
            metadata->failure_reason = drone::experiment_failure_reason(
                duration_reached, metrics->dropped(), metrics->error(),
                backend_failure);
            const bool success = metadata->failure_reason.empty();
            metadata->run_status = success ? "success" : "failed";
            drone::write_run_metadata(metadata_path, *metadata);
            if (!success) {
                std::cerr << "drone-sim: experiment metrics failed: "
                          << metadata->failure_reason << " " << metrics->error()
                          << " " << backend_failure
                          << " dropped=" << metrics->dropped() << '\n';
                return 3;
            }
        }
        if (!duration_reached) {
            std::cerr << "drone-sim: finite run interrupted before exact duration\n";
            return 3;
        }
        if (!backend_failure.empty()) {
            std::cerr << "drone-sim: backend readback failed: "
                      << backend_failure << '\n';
            return 3;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "drone-sim: " << error.what() << "\n\n" << drone::runner_usage();
        return 2;
    }
}
