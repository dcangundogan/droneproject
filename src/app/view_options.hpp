#pragma once

#include "render/camera.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

namespace drone {

struct ViewOptions {
    std::optional<std::filesystem::path> replay;
    render::CameraMode camera = render::CameraMode::orbit;
    std::uint64_t frames = 0;
    std::optional<std::filesystem::path> profile;
    std::optional<std::filesystem::path> screenshot;
    bool loop = false;
    int width = 1600;
    int height = 900;
    bool vsync = true;
    bool realistic = true;
    bool shadows = true;
    bool show_help = false;
};

[[nodiscard]] ViewOptions parse_view_options(int argc, const char* const* argv);
[[nodiscard]] std::string view_usage();

}  // namespace drone
