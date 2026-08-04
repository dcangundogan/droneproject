#include "app/options.hpp"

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
        throw std::invalid_argument(std::string("invalid value for ") + std::string(option));
    }
    return value;
}

double parse_duration(std::string_view text) {
    std::size_t consumed = 0;
    const double value = std::stod(std::string(text), &consumed);
    if (consumed != text.size() || value < 0.0) {
        throw std::invalid_argument("invalid value for --duration");
    }
    return value;
}

}  // namespace

RunnerOptions parse_options(int argc, const char* const* argv) {
    RunnerOptions options;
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
            options.duration = parse_duration(require_value(i, argc, argv));
        } else if (arg == "--seed") {
            options.seed = parse_integer<std::uint64_t>(require_value(i, argc, argv), arg);
        } else if (arg == "--ws-port") {
            const auto port = parse_integer<unsigned int>(require_value(i, argc, argv), arg);
            if (port == 0 || port > 65535) throw std::invalid_argument("--ws-port is out of range");
            options.websocket_port = static_cast<std::uint16_t>(port);
        } else if (arg == "--scenario") {
            options.scenario = std::string(require_value(i, argc, argv));
        } else if (arg == "--record") {
            options.recording = std::filesystem::path(require_value(i, argc, argv));
        } else {
            throw std::invalid_argument("unknown option: " + std::string(arg));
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
        "  --duration S               Simulated duration; 0 runs forever\n"
        "  --seed S                   Deterministic seed (default 42)\n"
        "  --scenario NAME            none, demo, patrol, survey, orbit, showcase, arrow_dance\n"
        "  --scenario-no-loop         Stop scenario sequencing after one pass\n"
        "  --websocket                Serve viewer protocol on port 8767\n"
        "  --ws-port PORT             Override the WebSocket port\n"
        "  --record PATH              Record protocol envelopes as JSONL\n";
}

}  // namespace drone
