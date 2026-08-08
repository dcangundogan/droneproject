#include "render/instances.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace drone::render {

InstanceBuffer::~InstanceBuffer() { destroy(); }

void InstanceBuffer::destroy() noexcept {
    if (buffer_ != 0) glFinish();
    for (auto& fence : fences_) {
        if (fence != nullptr) glDeleteSync(fence);
        fence = nullptr;
    }
    if (mapped_ != nullptr && buffer_ != 0) glUnmapNamedBuffer(buffer_);
    if (buffer_ != 0) glDeleteBuffers(1, &buffer_);
    buffer_ = 0;
    mapped_ = nullptr;
    capacity_ = 0;
    count_ = 0;
    slot_ = 0;
    writing_ = false;
    device_storage_ = false;
}

void InstanceBuffer::reset(std::size_t capacity) {
    if (!device_storage_ && capacity <= capacity_) return;
    constexpr std::size_t bytes_per_slot = sizeof(Instance);
    constexpr std::size_t multiplier = ring_depth_ * bytes_per_slot;
    if (capacity > static_cast<std::size_t>(std::numeric_limits<GLsizeiptr>::max()) /
                       multiplier) {
        throw std::length_error("instance buffer capacity is too large");
    }

    destroy();
    const auto bytes = static_cast<GLsizeiptr>(capacity * multiplier);
    constexpr GLbitfield flags =
        GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT;
    glCreateBuffers(1, &buffer_);
    glNamedBufferStorage(buffer_, bytes, nullptr, flags);
    mapped_ = static_cast<Instance*>(glMapNamedBufferRange(buffer_, 0, bytes, flags));
    if (mapped_ == nullptr) {
        glDeleteBuffers(1, &buffer_);
        buffer_ = 0;
        throw std::runtime_error("could not persistently map the instance buffer");
    }
    capacity_ = capacity;
}

void InstanceBuffer::reset_device(std::size_t capacity) {
    if (device_storage_ && capacity <= capacity_) return;
    if (capacity > static_cast<std::size_t>(
                       std::numeric_limits<GLsizeiptr>::max()) / sizeof(Instance)) {
        throw std::length_error("instance buffer capacity is too large");
    }
    destroy();
    const auto bytes = static_cast<GLsizeiptr>(capacity * sizeof(Instance));
    glCreateBuffers(1, &buffer_);
    glNamedBufferStorage(buffer_, bytes, nullptr, GL_DYNAMIC_STORAGE_BIT);
    capacity_ = capacity;
    device_storage_ = true;
}

std::span<Instance> InstanceBuffer::begin_write() noexcept {
    if (mapped_ == nullptr || capacity_ == 0) return {};
    GLsync& fence = fences_[slot_];
    if (fence != nullptr) {
        const GLenum result =
            glClientWaitSync(fence, GL_SYNC_FLUSH_COMMANDS_BIT, GL_TIMEOUT_IGNORED);
        if (result == GL_WAIT_FAILED) return {};
        glDeleteSync(fence);
        fence = nullptr;
    }
    writing_ = true;
    return {mapped_ + slot_ * capacity_, capacity_};
}

void InstanceBuffer::end_write(std::size_t count) noexcept {
    count_ = writing_ ? std::min(count, capacity_) : 0;
    writing_ = false;
}

void InstanceBuffer::publish_device_count(std::size_t count) noexcept {
    count_ = device_storage_ ? std::min(count, capacity_) : 0;
}

void InstanceBuffer::mark_draw_complete() noexcept {
    if (device_storage_) return;
    if (count_ != 0) fences_[slot_] = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    slot_ = (slot_ + 1) % ring_depth_;
}

std::size_t InstanceBuffer::slot_offset_bytes() const noexcept {
    return device_storage_ ? 0 : slot_ * capacity_ * sizeof(Instance);
}

}  // namespace drone::render
