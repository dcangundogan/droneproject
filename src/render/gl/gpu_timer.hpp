#pragma once

#include "render/profiler.hpp"

#include <glad/gl.h>

#include <array>
#include <cstddef>

namespace drone::render {

// Asynchronous GL_TIME_ELAPSED query ring. Results are consumed only after GL
// reports them available; profiling therefore never stalls the CPU waiting for
// the GPU. If the ring is saturated, that frame's GPU sample is skipped.
class GpuTimer {
public:
    GpuTimer(Profiler& profiler, Stage stage);
    ~GpuTimer();
    GpuTimer(const GpuTimer&) = delete;
    GpuTimer& operator=(const GpuTimer&) = delete;

    [[nodiscard]] bool begin() noexcept;
    void end() noexcept;

private:
    static constexpr std::size_t ring_depth_ = 8;

    Profiler& profiler_;
    Stage stage_;
    std::array<GLuint, ring_depth_> queries_{};
    std::array<bool, ring_depth_> pending_{};
    std::size_t slot_ = 0;
    bool active_ = false;
};

class ScopedGpuTimer {
public:
    explicit ScopedGpuTimer(GpuTimer& timer) noexcept
        : timer_(timer), active_(timer_.begin()) {}
    ~ScopedGpuTimer() { if (active_) timer_.end(); }

private:
    GpuTimer& timer_;
    bool active_;
};

}  // namespace drone::render
