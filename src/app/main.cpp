#include "app/options.hpp"
#include "app/scenario.hpp"
#include "core/backend.hpp"
#include "core/config.hpp"
#include "net/frame_recorder.hpp"
#include "net/unified_websocket_server.hpp"
#include "render/environment/pack.hpp"
#include "sim/simulation.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>

namespace {
std::atomic_bool stop_requested = false;
void request_stop(int) { stop_requested.store(true); }

drone::BackendKind select_backend(const drone::RunnerOptions& options) {
    if (options.backend == drone::BackendSelection::cpu) return drone::BackendKind::cpu_parallel;
    if (options.backend == drone::BackendSelection::gpu) return drone::BackendKind::cuda;
    return drone::pick_backend(options.drones, drone::cuda_runtime_available());
}
}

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

        const auto environment = drone::render::load_environment_pack(
            std::filesystem::path(DRONE_ASSET_DIR) / "environments/default");
        drone::net::UnifiedWebSocketServer publisher(
            "0.0.0.0", options.websocket_port, 0.02, options.drones
        );
        publisher.set_scenario(options.scenario);
        std::unique_ptr<drone::net::FrameRecorder> recorder;
        if (options.recording) {
            recorder = std::make_unique<drone::net::FrameRecorder>(*options.recording);
            recorder->start();
            publisher.add_tap([&recorder](std::string_view line) { recorder->on_line(line); });
        }
        const double epoch = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        publisher.set_obstacles(environment.obstacle_placements, 1, epoch);
        if (options.websocket) publisher.start();

        std::cout << "paralleldrone native | backend=" << drone::backend_name(backend_kind)
                  << " drones=" << options.drones
                  << " search=" << (options.neighbor_search == drone::NeighborSearch::spatial_grid ? "grid" : "all-pairs")
                  << " ws=" << (options.websocket ? std::to_string(options.websocket_port) : "off") << '\n';
        std::signal(SIGINT, request_stop);
        const auto started = std::chrono::steady_clock::now();
        double sim_time = 0.0;
        auto next_publish = started;

        if (scripted || backend_kind == drone::BackendKind::cpu_parallel) {
            drone::Simulation simulation(options.drones, options.neighbor_search);
            simulation.set_obstacles(environment.obstacle_placements);
            simulation.reset();
            drone::ScenarioRunner scenario(simulation, options.scenario, options.scenario_loop);
            if (!scripted) simulation.takeoff(environment.spawn.default_altitude);
            while (!stop_requested.load()) {
                scenario.tick();
                simulation.step();
                sim_time = simulation.time();
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_publish) {
                    publisher.broadcast_state(simulation.state(), sim_time);
                    next_publish = now + std::chrono::milliseconds(34);
                }
                if (options.duration > 0.0 &&
                    std::chrono::duration<double>(now - started).count() >= options.duration) break;
            }
        } else {
            drone::SimulationConfig config;
            config.num_drones = options.drones;
            auto backend = drone::make_backend(backend_kind, config, options.neighbor_search);
            while (!stop_requested.load()) {
                backend->build_neighbors();
                backend->compute_control(0.004F);
                backend->integrate(0.004F);
                sim_time += 0.004;
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_publish) {
                    publisher.broadcast_state(backend->read_state(), sim_time);
                    next_publish = now + std::chrono::milliseconds(34);
                }
                if (options.duration > 0.0 &&
                    std::chrono::duration<double>(now - started).count() >= options.duration) break;
            }
        }
        publisher.stop();
        if (recorder) recorder->stop();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "drone-sim: " << error.what() << "\n\n" << drone::runner_usage();
        return 2;
    }
}
