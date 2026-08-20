#include "app/view_options.hpp"

#include <charconv>
#include <stdexcept>
#include <string_view>

namespace drone {
namespace {

std::string_view require_value(int& index, int argc, const char* const* argv) {
    if (++index >= argc) {
        throw std::invalid_argument(std::string("missing value for ") + argv[index - 1]);
    }
    return argv[index];
}

template <typename T>
T parse_integer(std::string_view text, std::string_view option) {
    T value{};
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size()) {
        throw std::invalid_argument("invalid value for " + std::string(option));
    }
    return value;
}

render::CameraMode parse_camera(std::string_view value) {
    if (value == "orbit") return render::CameraMode::orbit;
    if (value == "path:orbit") return render::CameraMode::path_orbit;
    if (value == "fixed:viewer-default") return render::CameraMode::fixed_viewer_default;
    throw std::invalid_argument(
        "--camera must be orbit, path:orbit, or fixed:viewer-default");
}

bool parse_on_off(std::string_view value, std::string_view option) {
    if (value == "on") return true;
    if (value == "off") return false;
    throw std::invalid_argument(std::string(option) + " must be on or off");
}

int parse_msaa(std::string_view value) {
    if (value == "off" || value == "0") return 0;
    const int samples = parse_integer<int>(value, "--msaa");
    if (samples != 2 && samples != 4 && samples != 8) {
        throw std::invalid_argument("--msaa must be off, 0, 2, 4, or 8");
    }
    return samples;
}

ViewBackend parse_backend(std::string_view value) {
    if (value == "auto") return ViewBackend::automatic;
    if (value == "cpu") return ViewBackend::cpu;
    if (value == "gpu") return ViewBackend::cuda;
    throw std::invalid_argument("--backend must be auto, cpu, or gpu");
}

int parse_gcs_section(std::string_view value) {
    if (value == "overview") return 0;
    if (value == "swarm") return 1;
    if (value == "drones") return 2;
    if (value == "mission") return 3;
    if (value == "telemetry") return 4;
    if (value == "events") return 5;
    throw std::invalid_argument(
        "--gcs-section must be overview, swarm, drones, mission, telemetry, or events");
}

}  // namespace

ViewOptions parse_view_options(int argc, const char* const* argv) {
    ViewOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--help" || arg == "-h") {
            options.show_help = true;
        } else if (arg == "--loop") {
            options.loop = true;
        } else if (arg == "--realistic") {
            options.realistic = true;
        } else if (arg == "--debug") {
            options.realistic = false;
        } else if (arg == "--shadows") {
            options.shadows = parse_on_off(require_value(i, argc, argv), arg);
        } else if (arg == "--msaa") {
            options.msaa = parse_msaa(require_value(i, argc, argv));
        } else if (arg == "--quality") {
            render::QualityPreset preset;
            if (!render::parse_quality_preset(
                    require_value(i, argc, argv), preset)) {
                throw std::invalid_argument(
                    "--quality must be low, medium, high, or ultra");
            }
            options.quality = preset;
        } else if (arg == "--select-drone") {
            options.selected_drone = parse_integer<std::size_t>(
                require_value(i, argc, argv), arg);
        } else if (arg == "--gcs") {
            options.gcs = parse_on_off(require_value(i, argc, argv), arg);
        } else if (arg == "--gcs-section") {
            options.gcs_section = parse_gcs_section(require_value(i, argc, argv));
        } else if (arg == "--gcs-command") {
            options.gcs_command = std::string(require_value(i, argc, argv));
            if (*options.gcs_command != "hold") {
                throw std::invalid_argument("--gcs-command currently supports hold");
            }
        } else if (arg == "--environment") {
            options.environment = std::string(require_value(i, argc, argv));
            if (options.environment.empty()) {
                throw std::invalid_argument("--environment must not be empty");
            }
        } else if (arg == "--switch-environment") {
            options.switch_environment = std::string(require_value(i, argc, argv));
            if (options.switch_environment->empty()) {
                throw std::invalid_argument("--switch-environment must not be empty");
            }
        } else if (arg == "--switch-frame") {
            options.switch_frame = parse_integer<std::uint64_t>(
                require_value(i, argc, argv), arg);
        } else if (arg == "--replay") {
            options.replay = std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--live") {
            options.live = true;
        } else if (arg == "--backend") {
            options.backend = parse_backend(require_value(i, argc, argv));
        } else if (arg == "--drones") {
            options.drones = parse_integer<std::size_t>(require_value(i, argc, argv), arg);
            if (options.drones == 0) throw std::invalid_argument("--drones must be positive");
        } else if (arg == "--camera") {
            options.camera = parse_camera(require_value(i, argc, argv));
        } else if (arg == "--frames") {
            options.frames = parse_integer<std::uint64_t>(require_value(i, argc, argv), arg);
        } else if (arg == "--profile") {
            options.profile = std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--screenshot") {
            options.screenshot = std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--command-record") {
            options.command_recording =
                std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--command-replay") {
            options.command_playback =
                std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--width") {
            options.width = parse_integer<int>(require_value(i, argc, argv), arg);
            if (options.width <= 0) throw std::invalid_argument("--width must be positive");
        } else if (arg == "--height") {
            options.height = parse_integer<int>(require_value(i, argc, argv), arg);
            if (options.height <= 0) throw std::invalid_argument("--height must be positive");
        } else if (arg == "--vsync") {
            options.vsync = parse_on_off(require_value(i, argc, argv), arg);
        } else {
            throw std::invalid_argument("unknown option: " + std::string(arg));
        }
    }
    if (options.live && options.replay.has_value()) {
        throw std::invalid_argument("--live and --replay are mutually exclusive");
    }
    if ((options.command_recording.has_value() ||
         options.command_playback.has_value()) && !options.live) {
        throw std::invalid_argument(
            "--command-record and --command-replay require --live");
    }
    return options;
}

int effective_msaa_samples(const ViewOptions& options) noexcept {
    if (options.msaa.has_value()) return *options.msaa;
    if (options.quality.has_value()) {
        return render::quality_settings(*options.quality).msaa_samples;
    }
    return options.frames == 0 ? 2 : 0;
}

std::string view_usage() {
    return
        "Usage: drone-view [options]\n"
        "  --replay PATH             Load a protocol-v1 JSONL recording\n"
        "  --live                    Run the native engine in this process\n"
        "  --backend auto|cpu|gpu    Live engine backend (default auto)\n"
        "  --drones N                Live drone count (default 10000)\n"
        "  --loop                    Loop replay playback\n"
        "  --camera MODE             orbit, path:orbit, or fixed:viewer-default\n"
        "  --frames N                Exit after N rendered frames; 0 runs until closed\n"
        "  --profile PATH            Write frame timing CSV\n"
        "  --screenshot PATH         Save the final frame as PNG\n"
        "  --command-record PATH     Record issued commands to a JSONL sidecar\n"
        "  --command-replay PATH     Reissue a command JSONL sidecar by sim time\n"
        "  --width N --height N      Window dimensions (default 1600x900)\n"
        "  --vsync on|off            Enable or disable VSync (default on)\n"
        "  --realistic | --debug     Select initial visual mode\n"
        "  --shadows on|off          Enable R2 near-cascade shadows (default on)\n"
        "  --msaa off|0|2|4|8        Multisample AA (default 2 interactive, off scripted)\n"
        "  --quality LEVEL           R11 low, medium, high, or ultra preset\n"
        "  --select-drone N          Select drone N for scripted visual checks\n"
        "  --gcs on|off              Show the Ground Control Station (default off)\n"
        "  --gcs-section NAME        Initial GCS section, including mission map\n"
        "  --gcs-command hold        Issue a scripted command for acceptance\n"
        "  --environment ID          Initial environment pack (default default)\n"
        "  --switch-environment ID   Script a hot swap for acceptance runs\n"
        "  --switch-frame N          Frame that requests the scripted swap (default 120)\n";
}

}  // namespace drone
