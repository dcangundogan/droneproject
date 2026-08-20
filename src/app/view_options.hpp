#pragma once

#include "render/camera.hpp"
#include "render/visual_quality.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

namespace drone {

enum class ViewBackend { automatic, cpu, cuda };

struct ViewOptions {
    std::optional<std::filesystem::path> replay;
    bool live = false;
    ViewBackend backend = ViewBackend::automatic;
    std::size_t drones = 10000;
    render::CameraMode camera = render::CameraMode::orbit;
    std::uint64_t frames = 0;
    std::optional<std::filesystem::path> profile;
    std::optional<std::filesystem::path> screenshot;
    std::optional<std::filesystem::path> command_recording;
    std::optional<std::filesystem::path> command_playback;
    bool loop = false;
    int width = 1600;
    int height = 900;
    bool vsync = true;
    bool realistic = true;
    bool shadows = true;
    std::optional<int> msaa;
    std::optional<render::QualityPreset> quality;
    std::optional<std::size_t> selected_drone;
    bool gcs = false;
    int gcs_section = 0;
    std::optional<std::string> gcs_command;
    std::string environment = "default";
    std::optional<std::string> switch_environment;
    std::uint64_t switch_frame = 120;
    bool show_help = false;
};

[[nodiscard]] ViewOptions parse_view_options(int argc, const char* const* argv);
[[nodiscard]] std::string view_usage();
[[nodiscard]] int effective_msaa_samples(const ViewOptions& options) noexcept;

}  // namespace drone
