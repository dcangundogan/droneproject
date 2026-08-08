#pragma once

#ifdef DRONE_HAS_CUDA

#include "core/backend.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

namespace drone::render {

class CudaSelectionPacker {
public:
    CudaSelectionPacker();
    ~CudaSelectionPacker();
    CudaSelectionPacker(const CudaSelectionPacker&) = delete;
    CudaSelectionPacker& operator=(const CudaSelectionPacker&) = delete;

    void release() noexcept;
    void reset(unsigned int marker_buffer, std::size_t capacity);
    void pack(DeviceSwarmView state, std::span<const std::size_t> indices,
              std::uint64_t selection_revision);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render

#endif
