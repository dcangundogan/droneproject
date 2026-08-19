#include "render/cuda/instance_packer.hpp"

#ifdef DRONE_HAS_CUDA

#include "render/instance_data.hpp"

#include <glad/gl.h>
#include <cuda_gl_interop.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <array>
#include <cmath>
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

struct DevicePackConfig {
    float matrix[16];
    float camera[3];
    float l0_squared;
    float l1_squared;
    float bounding_radius;
    unsigned int l0_limit;
    unsigned int realistic;
};

__device__ float matrix_at(const float* m, int row, int column) {
    return m[column * 4 + row];
}

__device__ bool visible(const float* matrix, float x, float y, float z,
                        float radius) {
    const float px[4] = {x, y, z, 1.0F};
    float clip[4]{};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            clip[row] += matrix_at(matrix, row, column) * px[column];
        }
    }
    const float expanded = radius;
    return clip[0] >= -clip[3] - expanded && clip[0] <= clip[3] + expanded &&
           clip[1] >= -clip[3] - expanded && clip[1] <= clip[3] + expanded &&
           clip[2] >= -clip[3] - expanded && clip[2] <= clip[3] + expanded;
}

constexpr unsigned int distance_bins = 256;

__device__ unsigned int distance_bin(float distance_squared, float l0_squared) {
    return min(static_cast<unsigned int>(
        distance_squared / max(l0_squared, 1.0e-6F) * distance_bins),
        distance_bins - 1U);
}

__global__ void classify_instances(
    const float* positions, std::size_t count, unsigned int* histogram,
    DevicePackConfig config) {
    const std::size_t index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= count) return;
    const float x = positions[index * 3U];
    const float y = positions[index * 3U + 1U];
    const float z = positions[index * 3U + 2U];
    if (!visible(config.matrix, x, y, z, config.bounding_radius)) {
        return;
    }
    const float dx = x - config.camera[0];
    const float dy = y - config.camera[1];
    const float dz = z - config.camera[2];
    const float distance_squared = dx * dx + dy * dy + dz * dz;
    if (distance_squared <= config.l0_squared) {
        atomicAdd(histogram + distance_bin(distance_squared, config.l0_squared), 1U);
    }
}

// selection = {boundary bin, slots available in boundary bin, slots claimed}.
__global__ void choose_l0_boundary(
    const unsigned int* histogram, unsigned int limit,
    unsigned int* selection) {
    if (blockIdx.x != 0 || threadIdx.x != 0) return;
    unsigned int before = 0;
    for (unsigned int bin = 0; bin < distance_bins; ++bin) {
        const unsigned int next = before + histogram[bin];
        if (next >= limit) {
            selection[0] = bin;
            selection[1] = limit - before;
            return;
        }
        before = next;
    }
    selection[0] = distance_bins;
    selection[1] = 0U;
}

__global__ void pack_instances(
    const float* positions, const float* velocities, std::size_t count,
    unsigned int* selection,
    Instance* l0, Instance* l1, Instance* l2, unsigned int* counts,
    float* tactical_map_positions, DevicePackConfig config) {
    const std::size_t index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= count) return;
    const float x = positions[index * 3U];
    const float y = positions[index * 3U + 1U];
    const float z = positions[index * 3U + 2U];
    if (tactical_map_positions != nullptr) {
        tactical_map_positions[index * 2U] = x;
        tactical_map_positions[index * 2U + 1U] = y;
    }
    if (!visible(config.matrix, x, y, z, config.bounding_radius)) {
        atomicAdd(counts + 3, 1U);
        return;
    }

    const float dx = x - config.camera[0];
    const float dy = y - config.camera[1];
    const float dz = z - config.camera[2];
    const float distance_squared = dx * dx + dy * dy + dz * dz;
    const float vx = velocities[index * 3U];
    const float vy = velocities[index * 3U + 1U];
    const float yaw = (vx * vx + vy * vy) > 1.0e-8F ? atan2f(vy, vx) : 0.0F;
    const Instance instance{{x, y, z}, yaw,
                            config.realistic != 0U ? 0xFFFFFFFFU : 0xFF88FF00U};

    if (distance_squared <= config.l0_squared) {
        const unsigned int bin = distance_bin(distance_squared, config.l0_squared);
        bool use_l0 = bin < selection[0];
        if (bin == selection[0]) {
            use_l0 = atomicAdd(selection + 2, 1U) < selection[1];
        }
        if (use_l0) {
            const unsigned int slot = atomicAdd(counts, 1U);
            l0[slot] = instance;
            return;
        }
    }
    if (distance_squared <= config.l1_squared) {
        const unsigned int slot = atomicAdd(counts + 1, 1U);
        l1[slot] = instance;
    } else {
        const unsigned int slot = atomicAdd(counts + 2, 1U);
        l2[slot] = instance;
    }
}

struct ElementsCommand {
    unsigned int count;
    unsigned int instance_count;
    unsigned int first_index;
    unsigned int base_vertex;
    unsigned int base_instance;
};

struct ArraysCommand {
    unsigned int count;
    unsigned int instance_count;
    unsigned int first;
    unsigned int base_instance;
};

__global__ void build_draw_commands(
    unsigned char* storage, unsigned int l0_indices,
    unsigned int l1_indices, unsigned int rotor_indices) {
    if (blockIdx.x != 0 || threadIdx.x != 0) return;
    const auto* counts = reinterpret_cast<const unsigned int*>(storage);
    *reinterpret_cast<ElementsCommand*>(storage + CudaDrawLayout::l0_body) =
        {l0_indices, counts[0], 0U, 0U, 0U};
    *reinterpret_cast<ElementsCommand*>(storage + CudaDrawLayout::l1_body) =
        {l1_indices, counts[1], 0U, 0U, 0U};
    *reinterpret_cast<ElementsCommand*>(storage + CudaDrawLayout::l0_shadow) =
        {l1_indices, counts[0], 0U, 0U, 0U};
    *reinterpret_cast<ElementsCommand*>(storage + CudaDrawLayout::l1_shadow) =
        {l1_indices, counts[1], 0U, 0U, 0U};
    *reinterpret_cast<ElementsCommand*>(storage + CudaDrawLayout::rotors) =
        {rotor_indices, counts[0], 0U, 0U, 0U};
    *reinterpret_cast<ArraysCommand*>(storage + CudaDrawLayout::billboards) =
        {1U, counts[2], 0U, 0U};
}

}  // namespace

struct CudaInstancePacker::Impl {
    std::array<cudaGraphicsResource*, 5> resources{};
    std::size_t resource_count = 0;
    std::size_t capacity = 0;
    unsigned int* histogram = nullptr;
    unsigned int* selection = nullptr;

    ~Impl() { release(); }

    void release() noexcept {
        for (auto*& resource : resources) {
            if (resource != nullptr) cudaGraphicsUnregisterResource(resource);
            resource = nullptr;
        }
        cudaFree(histogram);
        cudaFree(selection);
        histogram = nullptr;
        selection = nullptr;
        capacity = 0;
        resource_count = 0;
    }
};

CudaInstancePacker::CudaInstancePacker() : impl_(std::make_unique<Impl>()) {
    unsigned int count = 0;
    int device = -1;
    check_cuda(cudaGLGetDevices(&count, &device, 1, cudaGLDeviceListCurrentFrame),
               "locate CUDA device for current OpenGL context");
    if (count == 0) throw std::runtime_error("OpenGL context has no CUDA interop device");
    check_cuda(cudaSetDevice(device), "select CUDA-OpenGL interop device");
}

CudaInstancePacker::~CudaInstancePacker() = default;

void CudaInstancePacker::release() noexcept { impl_->release(); }

void CudaInstancePacker::reset(
    unsigned int l0_buffer, unsigned int l1_buffer, unsigned int l2_buffer,
    unsigned int count_buffer, std::size_t capacity,
    unsigned int tactical_map_buffer) {
    impl_->release();
    const unsigned int buffers[] = {
        l0_buffer, l1_buffer, l2_buffer, count_buffer, tactical_map_buffer};
    impl_->resource_count = tactical_map_buffer != 0 ? 5U : 4U;
    for (std::size_t i = 0; i < impl_->resource_count; ++i) {
        check_cuda(cudaGraphicsGLRegisterBuffer(
            &impl_->resources[i], buffers[i], cudaGraphicsRegisterFlagsWriteDiscard),
            "register OpenGL instance buffer with CUDA");
    }
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&impl_->histogram),
        distance_bins * sizeof(unsigned int)), "allocate CUDA L0 histogram");
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&impl_->selection), 3U * sizeof(unsigned int)),
        "allocate CUDA L0 selection state");
    impl_->capacity = capacity;
}

PackedDroneCounts CudaInstancePacker::pack(
    DeviceSwarmView state, const float* matrix, const float* camera,
    bool realistic, const DroneLodConfig& config,
    unsigned int l0_index_count, unsigned int l1_index_count,
    unsigned int rotor_index_count, bool update_tactical_map) {
    if (state.count > impl_->capacity) {
        throw std::length_error("CUDA instance pack exceeds registered capacity");
    }
    const std::size_t mapped_resource_count =
        update_tactical_map ? impl_->resource_count
                            : std::min<std::size_t>(impl_->resource_count, 4U);
    check_cuda(cudaGraphicsMapResources(
        static_cast<int>(mapped_resource_count), impl_->resources.data()),
        "map CUDA-OpenGL instance buffers");

    std::array<void*, 5> pointers{};
    std::array<std::size_t, 5> sizes{};
    for (std::size_t i = 0; i < mapped_resource_count; ++i) {
        check_cuda(cudaGraphicsResourceGetMappedPointer(
            &pointers[i], &sizes[i], impl_->resources[i]),
            "get mapped CUDA-OpenGL buffer pointer");
    }
    check_cuda(cudaMemset(pointers[3], 0, CudaDrawLayout::bytes),
               "clear CUDA pack counters");
    check_cuda(cudaMemset(impl_->histogram, 0,
                          distance_bins * sizeof(unsigned int)),
               "clear CUDA L0 histogram");
    check_cuda(cudaMemset(impl_->selection, 0, 3U * sizeof(unsigned int)),
               "clear CUDA L0 selection state");

    DevicePackConfig device_config{};
    std::copy_n(matrix, 16, device_config.matrix);
    std::copy_n(camera, 3, device_config.camera);
    device_config.l0_squared = config.l0_distance * config.l0_distance;
    device_config.l1_squared = config.l1_distance * config.l1_distance;
    device_config.bounding_radius = config.bounding_radius;
    device_config.l0_limit = static_cast<unsigned int>(
        std::min(config.l0_limit, impl_->capacity));
    device_config.realistic = realistic ? 1U : 0U;

    constexpr unsigned int block_size = 256;
    const unsigned int blocks = static_cast<unsigned int>(
        (state.count + block_size - 1U) / block_size);
    if (blocks != 0U) {
        classify_instances<<<blocks, block_size>>>(
            state.positions_xyz, state.count, impl_->histogram, device_config);
        check_cuda(cudaGetLastError(), "launch CUDA instance classification");
        choose_l0_boundary<<<1, 1>>>(
            impl_->histogram, device_config.l0_limit, impl_->selection);
        check_cuda(cudaGetLastError(), "choose CUDA L0 distance boundary");
        pack_instances<<<blocks, block_size>>>(
            state.positions_xyz, state.velocities_xyz, state.count,
            impl_->selection,
            static_cast<Instance*>(pointers[0]),
            static_cast<Instance*>(pointers[1]),
            static_cast<Instance*>(pointers[2]),
            static_cast<unsigned int*>(pointers[3]),
            static_cast<float*>(pointers[4]), device_config);
        check_cuda(cudaGetLastError(), "launch CUDA instance pack");
    }
    build_draw_commands<<<1, 1>>>(
        static_cast<unsigned char*>(pointers[3]), l0_index_count,
        l1_index_count, rotor_index_count);
    check_cuda(cudaGetLastError(), "build CUDA indirect draw commands");
    check_cuda(cudaGraphicsUnmapResources(
        static_cast<int>(mapped_resource_count), impl_->resources.data()),
        "unmap CUDA-OpenGL instance buffers");
    return {};
}

}  // namespace drone::render

#endif
