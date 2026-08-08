#pragma once

#include "render/gl/gpu_timer.hpp"

#include <cstdint>
#include <string_view>

namespace drone::render {

class Profiler;
class ReplaySource;
class Renderer;
class Window;

class Hud {
public:
    Hud(Window& window, Profiler& profiler);
    ~Hud();
    Hud(const Hud&) = delete;
    Hud& operator=(const Hud&) = delete;

    // `source` may be null. A non-empty error is rendered prominently while
    // leaving the empty scene and controls responsive.
    void draw(const Profiler& profiler, ReplaySource* source,
              Renderer& renderer, std::string_view error,
              std::uint64_t frame_index);

private:
    GpuTimer ui_gpu_timer_;
};

}  // namespace drone::render
