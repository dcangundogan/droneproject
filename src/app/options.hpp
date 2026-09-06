#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "core/ablation.hpp"
#include "core/backend.hpp"

namespace drone {

enum class BackendSelection {
    cpu,
    gpu,
    automatic,
};

struct RunnerOptions {
    BackendSelection backend = BackendSelection::automatic;
    NeighborSearch neighbor_search = NeighborSearch::spatial_grid;
    ControllerAblation controller = ControllerAblation::apf_full;
    float formation_spacing = 0.0F;
    std::size_t drones = 25;
    double duration = 0.0;
    std::uint64_t seed = 42;
    std::optional<std::filesystem::path> metrics;
    std::optional<std::filesystem::path> metadata;
    double metrics_period = 0.25;
    bool headless = false;
    bool websocket = false;
    std::uint16_t websocket_port = 8767;
    std::string websocket_host = "127.0.0.1";
    std::string scenario = "none";
    bool scenario_loop = true;
    std::optional<std::filesystem::path> recording;
    bool show_help = false;
};

[[nodiscard]] RunnerOptions parse_options(int argc, const char* const* argv);
[[nodiscard]] std::string runner_usage();

}  // namespace drone
