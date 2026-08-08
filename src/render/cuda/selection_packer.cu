#include "render/cuda/selection_packer.hpp"

#ifdef DRONE_HAS_CUDA

#include "render/instance_data.hpp"
#include "render/selection_marker.hpp"

#include <glad/gl.h>
#include <cuda_gl_interop.h>
#include <cuda_runtime_api.h>

#include <stdexcept>
#include <string>

namespace drone::render {
namespace {

void check_cuda(cudaError_t result, const char* operation) {
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string(operation) + ": " + cudaGetErrorString(result));
    }
}

__global__ void gather_selection_markers(
    const float* positions, std::size_t drone_count,
    const std::size_t* indices, std::size_t marker_count, Instance* markers) {
    const std::size_t marker = blockIdx.x * blockDim.x + threadIdx.x;
    if (marker >= marker_count) return;
    const std::size_t drone = indices[marker];
    if (drone >= drone_count) {
        markers[marker] = {{0.0F, 0.0F, -1.0e9F}, 0.0F, 0U};
        return;
    }
    markers[marker] = {
        {positions[drone * 3U], positions[drone * 3U + 1U],
         positions[drone * 3U + 2U] + 0.12F},
        0.0F, selection_marker_color};
}

}  // namespace

struct CudaSelectionPacker::Impl {
    cudaGraphicsResource* marker_resource = nullptr;
    std::size_t* device_indices = nullptr;
    std::size_t capacity = 0;
    std::size_t uploaded_count = 0;
    std::uint64_t uploaded_revision = static_cast<std::uint64_t>(-1);

    ~Impl() { release(); }

    void release() noexcept {
        if (marker_resource != nullptr) {
            cudaGraphicsUnregisterResource(marker_resource);
            marker_resource = nullptr;
        }
        cudaFree(device_indices);
        device_indices = nullptr;
        capacity = 0;
        uploaded_count = 0;
        uploaded_revision = static_cast<std::uint64_t>(-1);
    }
};

CudaSelectionPacker::CudaSelectionPacker() : impl_(std::make_unique<Impl>()) {
    unsigned int count = 0;
    int device = -1;
    check_cuda(cudaGLGetDevices(&count, &device, 1, cudaGLDeviceListCurrentFrame),
               "locate CUDA device for selection marker interop");
    if (count == 0) {
        throw std::runtime_error("OpenGL context has no CUDA interop device");
    }
    check_cuda(cudaSetDevice(device), "select CUDA-OpenGL interop device");
}

CudaSelectionPacker::~CudaSelectionPacker() = default;

void CudaSelectionPacker::release() noexcept { impl_->release(); }

void CudaSelectionPacker::reset(
    unsigned int marker_buffer, std::size_t capacity) {
    impl_->release();
    check_cuda(cudaGraphicsGLRegisterBuffer(
                   &impl_->marker_resource, marker_buffer,
                   cudaGraphicsRegisterFlagsWriteDiscard),
               "register OpenGL selection marker buffer with CUDA");
    check_cuda(cudaMalloc(
                   reinterpret_cast<void**>(&impl_->device_indices),
                   capacity * sizeof(std::size_t)),
               "allocate CUDA selection indices");
    impl_->capacity = capacity;
}

void CudaSelectionPacker::pack(
    DeviceSwarmView state, std::span<const std::size_t> indices,
    std::uint64_t selection_revision) {
    if (indices.size() > impl_->capacity) {
        throw std::length_error("CUDA selection pack exceeds registered capacity");
    }
    if (indices.empty()) return;
    if (selection_revision != impl_->uploaded_revision ||
        indices.size() != impl_->uploaded_count) {
        check_cuda(cudaMemcpy(
                       impl_->device_indices, indices.data(),
                       indices.size_bytes(), cudaMemcpyHostToDevice),
                   "upload CUDA selection indices");
        impl_->uploaded_revision = selection_revision;
        impl_->uploaded_count = indices.size();
    }

    check_cuda(cudaGraphicsMapResources(1, &impl_->marker_resource),
               "map CUDA-OpenGL selection marker buffer");
    void* output = nullptr;
    std::size_t output_bytes = 0;
    check_cuda(cudaGraphicsResourceGetMappedPointer(
                   &output, &output_bytes, impl_->marker_resource),
               "get mapped CUDA selection marker buffer");
    if (output_bytes < indices.size() * sizeof(Instance)) {
        cudaGraphicsUnmapResources(1, &impl_->marker_resource);
        throw std::length_error("mapped CUDA selection marker buffer is too small");
    }

    constexpr unsigned int block_size = 128;
    const auto blocks = static_cast<unsigned int>(
        (indices.size() + block_size - 1U) / block_size);
    gather_selection_markers<<<blocks, block_size>>>(
        state.positions_xyz, state.count, impl_->device_indices, indices.size(),
        static_cast<Instance*>(output));
    check_cuda(cudaGetLastError(), "launch CUDA selection marker gather");
    check_cuda(cudaGraphicsUnmapResources(1, &impl_->marker_resource),
               "unmap CUDA-OpenGL selection marker buffer");
}

}  // namespace drone::render

#endif
