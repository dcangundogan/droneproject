#include "app/view_options.hpp"
#include "render/camera.hpp"
#include "render/hud.hpp"
#include "render/profiler.hpp"
#include "render/renderer.hpp"
#include "render/replay/source.hpp"
#include "render/live/source.hpp"
#include "render/selection_state.hpp"
#include "render/window.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
    try {
        const auto options = drone::parse_view_options(argc, argv);
        if (options.show_help) {
            std::cout << drone::view_usage();
            return 0;
        }

        drone::render::Window window(
            {options.width, options.height, "Drone Swarm", options.vsync});
        std::unique_ptr<drone::render::ReplaySource> source;
        std::unique_ptr<drone::render::LiveSource> live_source;
        std::string replay_error;
        if (options.replay.has_value()) {
            try {
                source = std::make_unique<drone::render::ReplaySource>(*options.replay);
                source->set_loop(options.loop);
            } catch (const std::exception& error) {
                // Scripted verification must fail loudly; an interactive run
                // stays open and shows the same diagnostic in the HUD.
                if (options.frames != 0) throw;
                replay_error = error.what();
            }
        }
        if (options.live) {
            drone::BackendKind backend = drone::BackendKind::cpu_parallel;
            if (options.backend == drone::ViewBackend::cuda) {
                backend = drone::BackendKind::cuda;
            } else if (options.backend == drone::ViewBackend::automatic) {
                backend = drone::pick_backend(
                    options.drones, drone::cuda_runtime_available());
            }
            live_source = std::make_unique<drone::render::LiveSource>(
                options.drones, backend);
        }

        if (options.frames > static_cast<std::uint64_t>(
                                 std::numeric_limits<std::size_t>::max())) {
            throw std::invalid_argument("--frames is too large for this platform");
        }
        const std::size_t profile_window = std::max<std::size_t>(
            1024, static_cast<std::size_t>(options.frames));
        drone::render::Profiler profiler(profile_window);
        drone::render::SelectionState selection;
        if (options.selected_drone.has_value()) {
            selection.select_only(*options.selected_drone);
        }
        if (options.command_recording.has_value() &&
            !live_source->start_command_recording(*options.command_recording)) {
            throw std::runtime_error(live_source->command_io_error());
        }
        if (options.command_playback.has_value() &&
            !live_source->load_command_playback(*options.command_playback)) {
            throw std::runtime_error(live_source->command_io_error());
        }
        if (options.gcs_command.has_value()) {
            if (live_source == nullptr) {
                throw std::invalid_argument("--gcs-command requires --live");
            }
            drone::CommandRequest request;
            request.type = drone::CommandType::hold;
            request.target.kind = options.selected_drone.has_value()
                ? drone::CommandTargetKind::selection
                : drone::CommandTargetKind::all;
            if (!live_source->issue_command(request, selection.indices()).has_value()) {
                throw std::runtime_error("could not queue scripted GCS command");
            }
        }
        drone::render::Renderer renderer(
            window, profiler, selection, std::filesystem::path(DRONE_ASSET_DIR),
            options.realistic, options.shadows, options.environment,
            drone::effective_msaa_samples(options),
            options.quality.value_or(drone::render::QualityPreset::low));
        renderer.set_source(source.get());
        if (live_source != nullptr) renderer.set_live_source(live_source.get());
        drone::render::Hud hud(
            window, profiler, selection, options.gcs, options.gcs_section);
        drone::render::Camera camera;
        camera.set_mode(options.camera);

        std::uint64_t frame = 0;
        auto previous = std::chrono::steady_clock::now();
        while (!window.should_close() && (options.frames == 0 || frame < options.frames)) {
            const auto now = std::chrono::steady_clock::now();
            const std::chrono::duration<double> delta = now - previous;
            previous = now;

            profiler.begin_frame();
            {
                drone::render::ScopedCpuTimer timer(profiler, drone::render::Stage::frame);
                window.poll();
                if (options.switch_environment.has_value() &&
                    frame == options.switch_frame &&
                    !renderer.request_environment(*options.switch_environment)) {
                    throw std::runtime_error(
                        "could not request environment pack: " +
                        *options.switch_environment);
                }
                if (source != nullptr) source->advance(delta.count());
                if (live_source != nullptr) {
                    drone::render::ScopedCpuTimer sim_timer(
                        profiler, drone::render::Stage::sim);
                    live_source->advance(delta.count());
                }
                if (live_source != nullptr && live_source->operations_prepared()) {
                    drone::render::ScopedCpuTimer telemetry_timer(
                        profiler, drone::render::Stage::telemetry);
                    live_source->refresh_operations();
                } else if (live_source != nullptr && live_source->operations_due()) {
                    drone::render::ScopedCpuTimer readback_timer(
                        profiler, drone::render::Stage::telemetry_readback);
                    live_source->prepare_operations();
                }
                renderer.draw(camera, frame, static_cast<float>(delta.count()));
                {
                    drone::render::ScopedCpuTimer ui_timer(
                        profiler, drone::render::Stage::ui);
                    hud.draw(profiler, source.get(), live_source.get(), renderer,
                             camera, replay_error, frame);
                }
            }
            {
                drone::render::ScopedCpuTimer timer(profiler, drone::render::Stage::present);
                window.swap();
            }
            profiler.end_frame();
            ++frame;
        }

        if (live_source != nullptr) live_source->stop_command_recording();
        if (options.screenshot.has_value() && !window.save_screenshot(*options.screenshot)) {
            throw std::runtime_error("could not write screenshot: " +
                                     options.screenshot->string());
        }
        if (options.profile.has_value()) {
            std::error_code error;
            if (!options.profile->parent_path().empty()) {
                std::filesystem::create_directories(options.profile->parent_path(), error);
                if (error) {
                    throw std::runtime_error("could not create profile directory: " +
                                             options.profile->parent_path().string());
                }
            }
            profiler.write_csv(*options.profile);
        }
        if (options.switch_environment.has_value()) {
            std::cout << "environment_swap id="
                      << renderer.environment_id(renderer.active_environment_index())
                      << " cpu_ms=" << renderer.last_environment_swap_ms()
                      << " frame=" << renderer.last_environment_swap_frame()
                      << " obstacle_generation=" << renderer.obstacle_generation() << '\n';
            if (renderer.environment_id(renderer.active_environment_index()) !=
                *options.switch_environment) {
                throw std::runtime_error("scripted environment switch did not complete");
            }
        }
        if (options.gcs_command.has_value()) {
            const auto& history = live_source->command_center().history();
            if (history.empty() ||
                history.back().status != drone::CommandStatus::completed) {
                throw std::runtime_error("scripted GCS command did not complete");
            }
            std::cout << "gcs_command id=" << history.back().id
                      << " status="
                      << drone::CommandCenter::status_name(history.back().status)
                      << " target=" << history.back().target_label << '\n';
        }
        if (options.command_playback.has_value() && options.frames != 0) {
            if (live_source->command_playback_remaining() != 0U) {
                throw std::runtime_error(
                    "scripted command sidecar playback did not issue every command");
            }
            const auto& history = live_source->command_center().history();
            const bool incomplete = std::any_of(
                history.begin(), history.end(), [](const drone::CommandRecord& record) {
                    return record.status == drone::CommandStatus::queued ||
                           record.status == drone::CommandStatus::executing;
                });
            if (incomplete) {
                throw std::runtime_error(
                    "scripted command sidecar playback did not complete");
            }
            std::cout << "command_replay completed=" << history.size() << '\n';
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "drone-view: " << error.what() << '\n';
        return 2;
    }
}
