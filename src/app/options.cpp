#include "app/options.hpp"

#include <charconv>
#include <cmath>
#include <limits>
#include <optional>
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
        throw std::invalid_argument(std::string("invalid value for ") + std::string(option));
    }
    return value;
}

double parse_nonnegative_duration(std::string_view text, std::string_view option) {
    std::size_t consumed = 0;
    const double value = std::stod(std::string(text), &consumed);
    if (consumed != text.size() || !std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument("invalid value for " + std::string(option));
    }
    return value;
}

double parse_positive_duration(std::string_view text, std::string_view option) {
    const double value = parse_nonnegative_duration(text, option);
    if (value <= 0.0) {
        throw std::invalid_argument(std::string(option) + " must be positive");
    }
    return value;
}

}  // namespace

RunnerOptions parse_options(int argc, const char* const* argv) {
    RunnerOptions options;
    std::optional<double> duration_alias;
    std::optional<double> simulation_duration;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--help" || arg == "-h") {
            options.show_help = true;
        } else if (arg == "--headless") {
            options.headless = true;
        } else if (arg == "--all-pairs") {
            options.neighbor_search = NeighborSearch::all_pairs;
        } else if (arg == "--websocket" || arg == "--enable-websocket") {
            options.websocket = true;
        } else if (arg == "--no-websocket") {
            options.websocket = false;
        } else if (arg == "--scenario-no-loop") {
            options.scenario_loop = false;
        } else if (arg == "--backend") {
            const auto value = require_value(i, argc, argv);
            if (value == "cpu") options.backend = BackendSelection::cpu;
            else if (value == "gpu") options.backend = BackendSelection::gpu;
            else if (value == "auto") options.backend = BackendSelection::automatic;
            else throw std::invalid_argument("--backend must be cpu, gpu, or auto");
        } else if (arg == "--drones") {
            options.drones = parse_integer<std::size_t>(require_value(i, argc, argv), arg);
            if (options.drones == 0) throw std::invalid_argument("--drones must be positive");
        } else if (arg == "--duration") {
            duration_alias = parse_nonnegative_duration(require_value(i, argc, argv), arg);
        } else if (arg == "--sim-duration") {
            simulation_duration = parse_nonnegative_duration(require_value(i, argc, argv), arg);
        } else if (arg == "--seed") {
            options.seed = parse_integer<std::uint64_t>(require_value(i, argc, argv), arg);
        } else if (arg == "--metrics") {
            options.metrics = std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--metadata") {
            options.metadata = std::filesystem::path(require_value(i, argc, argv));
        } else if (arg == "--metrics-period") {
            options.metrics_period = parse_positive_duration(require_value(i, argc, argv), arg);
        } else if (arg == "--formation-spacing") {
            const double spacing =
                parse_positive_duration(require_value(i, argc, argv), arg);
            if (spacing > std::numeric_limits<float>::max()) {
                throw std::invalid_argument("--formation-spacing is out of range");
            }
            options.formation_spacing = static_cast<float>(spacing);
            if (options.formation_spacing <= 0.0F) {
                throw std::invalid_argument("--formation-spacing is out of range");
            }
        } else if (arg == "--ws-port") {
            const auto port = parse_integer<unsigned int>(require_value(i, argc, argv), arg);
            if (port == 0 || port > 65535) throw std::invalid_argument("--ws-port is out of range");
            options.websocket_port = static_cast<std::uint16_t>(port);
        } else if (arg == "--websocket-host") {
            const auto value = require_value(i, argc, argv);
            if (value.empty()) {
                throw std::invalid_argument("--websocket-host must not be empty");
            }
            options.websocket_host = std::string(value);
        } else if (arg == "--scenario") {
            options.scenario = std::string(require_value(i, argc, argv));
        } else if (arg == "--controller") {
            const auto value = require_value(i, argc, argv);
            if (!parse_controller_ablation(value, options.controller)) {
                throw std::invalid_argument(
                    "--controller must be one of: " +
                    std::string(controller_ablation_names()));
            }
        } else if (arg == "--record") {
            options.recording = std::filesystem::path(require_value(i, argc, argv));
        } else {
            throw std::invalid_argument("unknown option: " + std::string(arg));
        }
    }
    if (duration_alias && simulation_duration && *duration_alias != *simulation_duration) {
        throw std::invalid_argument("--duration and --sim-duration must match");
    }
    if (simulation_duration) options.duration = *simulation_duration;
    else if (duration_alias) options.duration = *duration_alias;
    if (options.metrics && options.duration <= 0.0) {
        throw std::invalid_argument("--metrics requires a positive simulated duration");
    }
    if (options.metadata && !options.metrics) {
        throw std::invalid_argument("--metadata requires --metrics");
    }
    if (options.formation_spacing > 0.0F) {
        // Spacing-based formations have radius below (N + 5) * spacing.
        // Reserve headroom for centre offsets and both squared float deltas
        // used by slot assignment, which cannot operate on infinite costs.
        const double maximum_spacing =
            std::sqrt(static_cast<double>(std::numeric_limits<float>::max())) /
            (8.0 * (static_cast<double>(options.drones) + 5.0));
        if (options.formation_spacing > maximum_spacing) {
            throw std::invalid_argument("--formation-spacing is too large for --drones");
        }
    }
    return options;
}

std::string runner_usage() {
    return
        "Usage: drone-sim [options]\n"
        "  --backend {cpu|gpu|auto}  Select compute backend\n"
        "  --all-pairs                Disable the spatial grid\n"
        "  --headless                 Run without a native renderer\n"
        "  --drones N                 Drone count (default 25)\n"
        "  --sim-duration S           Exact simulated duration; 0 runs forever\n"
        "  --duration S               Compatibility alias for --sim-duration\n"
        "  --seed S                   Deterministic seed (default 42)\n"
        "  --metrics PATH             Write p2-v1 experiment metrics CSV\n"
        "  --metrics-period S         Requested sample cadence (default 0.25)\n"
        "  --formation-spacing S      Pin formation spacing in metres;\n"
        "                             omit for automatic spacing\n"
        "  --metadata PATH            Override metrics metadata sidecar path\n"
        "  --scenario NAME            none, demo, patrol, survey, orbit, showcase, arrow_dance\n"
        "  --controller NAME          APF ablation: apf-full, apf-no-tangent,\n"
        "                             apf-no-lookahead, apf-no-closing-rate,\n"
        "                             apf-naive (default apf-full);\n"
        "                             ablations of a single APF controller family\n"
        "  --scenario-no-loop         Stop scenario sequencing after one pass\n"
        "  --websocket                Serve viewer protocol on port 8767\n"
        "  --ws-port PORT             Override the WebSocket port\n"
        "  --websocket-host ADDRESS   Publisher bind address (default 127.0.0.1)\n"
        "  --record PATH              Record protocol envelopes as JSONL\n";
}

}  // namespace drone
