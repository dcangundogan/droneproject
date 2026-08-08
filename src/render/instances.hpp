#pragma once

#include "render/instance_data.hpp"

#include <glad/gl.h>

#include <array>
#include <cstddef>
#include <span>

namespace drone::render {

class InstanceBuffer {
public:
    InstanceBuffer() = default;
    ~InstanceBuffer();
    InstanceBuffer(const InstanceBuffer&) = delete;
    InstanceBuffer& operator=(const InstanceBuffer&) = delete;

    // Allocates triple-buffered persistent storage once; subsequent calls
    // retain it unless the requested capacity grows.
    void reset(std::size_t capacity);
    // Allocates one unmapped VBO suitable for CUDA graphics registration.
    // Switching storage modes recreates the buffer even at equal capacity.
    void reset_device(std::size_t capacity);
    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }

    // Waits for the current ring slot, then exposes its mapped memory for
    // direct in-place packing. No allocation occurs on this path.
    [[nodiscard]] std::span<Instance> begin_write() noexcept;
    void end_write(std::size_t count) noexcept;
    void publish_device_count(std::size_t count) noexcept;

    // Must be called after the draw which consumes the published slot. The
    // fence belongs after that draw, never between packing and drawing.
    void mark_draw_complete() noexcept;

    [[nodiscard]] std::size_t count() const noexcept { return count_; }
    [[nodiscard]] unsigned int buffer() const noexcept { return buffer_; }
    [[nodiscard]] std::size_t slot_offset_bytes() const noexcept;

private:
    static constexpr std::size_t ring_depth_ = 3;
    void destroy() noexcept;

    GLuint buffer_ = 0;
    Instance* mapped_ = nullptr;
    std::size_t capacity_ = 0;
    std::size_t count_ = 0;
    std::size_t slot_ = 0;
    bool writing_ = false;
    bool device_storage_ = false;
    std::array<GLsync, ring_depth_> fences_{};
};

}  // namespace drone::render
