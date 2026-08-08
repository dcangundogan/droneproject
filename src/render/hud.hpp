#pragma once

#include <cstdint>
#include <string_view>

namespace drone::render {

class Profiler;
class ReplaySource;
class Window;

class Hud {
public:
    explicit Hud(Window& window);
    ~Hud();
    Hud(const Hud&) = delete;
    Hud& operator=(const Hud&) = delete;

    // `source` may be null. A non-empty error is rendered prominently while
    // leaving the empty scene and controls responsive.
    void draw(const Profiler& profiler, ReplaySource* source,
              std::string_view error, std::uint64_t frame_index);
};

}  // namespace drone::render
