#include "cuda/simulation_grid.hpp"

#include <algorithm>
#include <bit>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <cub/device/device_radix_sort.cuh>
#include <cub/device/device_scan.cuh>

namespace drone::cuda {
namespace {

constexpr int threads_per_block = 256;

void check_cuda(cudaError_t result, const char* operation) {
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string(operation) + ": " + cudaGetErrorString(result));
    }
}

__device__ std::uint32_t hash_cell(
    int x, int y, int z, std::uint32_t bucket_mask) {
    const auto ux = static_cast<std::uint32_t>(x);
    const auto uy = static_cast<std::uint32_t>(y);
    const auto uz = static_cast<std::uint32_t>(z);
    return (ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U) & bucket_mask;
}

__global__ void make_keys_kernel(
    const float* __restrict__ positions,
    std::uint64_t* __restrict__ keys,
    std::uint32_t* __restrict__ counts,
    int count, float cell_size, std::uint32_t bucket_mask) {
    const int index = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (index >= count) return;
    const int cell_x = __float2int_rd(positions[index * 3] / cell_size);
    const int cell_y = __float2int_rd(positions[index * 3 + 1] / cell_size);
    const int cell_z = __float2int_rd(positions[index * 3 + 2] / cell_size);
    const std::uint32_t bucket = hash_cell(
        cell_x, cell_y, cell_z, bucket_mask);
    keys[index] = (static_cast<std::uint64_t>(bucket) << 32U) |
        static_cast<std::uint32_t>(index);
    atomicAdd(&counts[bucket], 1U);
}

__global__ void finish_offsets_kernel(
    std::uint32_t* offsets, std::uint32_t bucket_count,
    std::uint32_t count) {
    if (blockIdx.x == 0U && threadIdx.x == 0U) {
        offsets[bucket_count] = count;
    }
}

int block_count(std::size_t count) {
    return static_cast<int>((count + threads_per_block - 1U) /
        threads_per_block);
}

}  // namespace

SimulationGrid::SimulationGrid(std::size_t count, float cell_size) {
    reset(count, cell_size);
}

SimulationGrid::~SimulationGrid() { release(); }

void SimulationGrid::release() noexcept {
    cudaFree(unsorted_keys_);
    cudaFree(sorted_keys_);
    cudaFree(counts_);
    cudaFree(offsets_);
    cudaFree(sort_temp_);
    cudaFree(scan_temp_);
    unsorted_keys_ = nullptr;
    sorted_keys_ = nullptr;
    counts_ = nullptr;
    offsets_ = nullptr;
    sort_temp_ = nullptr;
    scan_temp_ = nullptr;
    sort_temp_bytes_ = 0U;
    scan_temp_bytes_ = 0U;
    count_ = 0U;
    bucket_count_ = 0U;
}

void SimulationGrid::reset(std::size_t count, float cell_size) {
    release();
    if (count > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        throw std::length_error("CUDA simulation grid supports at most INT_MAX drones");
    }
    count_ = count;
    cell_size_ = cell_size;
    bucket_count_ = std::bit_ceil(std::max<std::size_t>(64U, count * 2U));
    if (count_ == 0U) return;

    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&unsorted_keys_), count_ * sizeof(std::uint64_t)),
        "cudaMalloc simulation grid input keys");
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&sorted_keys_), count_ * sizeof(std::uint64_t)),
        "cudaMalloc simulation grid sorted keys");
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&counts_), bucket_count_ * sizeof(std::uint32_t)),
        "cudaMalloc simulation grid counts");
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&offsets_),
        (bucket_count_ + 1U) * sizeof(std::uint32_t)),
        "cudaMalloc simulation grid offsets");

    check_cuda(cub::DeviceRadixSort::SortKeys(
        nullptr, sort_temp_bytes_, unsorted_keys_, sorted_keys_,
        static_cast<int>(count_)), "query simulation grid radix storage");
    if (sort_temp_bytes_ != 0U) {
        check_cuda(cudaMalloc(&sort_temp_, sort_temp_bytes_),
                   "cudaMalloc simulation grid radix storage");
    }
    check_cuda(cub::DeviceScan::ExclusiveSum(
        nullptr, scan_temp_bytes_, counts_, offsets_,
        static_cast<int>(bucket_count_)), "query simulation grid scan storage");
    if (scan_temp_bytes_ != 0U) {
        check_cuda(cudaMalloc(&scan_temp_, scan_temp_bytes_),
                   "cudaMalloc simulation grid scan storage");
    }
}

void SimulationGrid::build(
    const float* device_positions, cudaStream_t stream) {
    if (count_ == 0U) return;
    check_cuda(cudaMemsetAsync(
        counts_, 0, bucket_count_ * sizeof(std::uint32_t), stream),
        "clear simulation grid counts");
    make_keys_kernel<<<block_count(count_), threads_per_block, 0, stream>>>(
        device_positions, unsorted_keys_, counts_, static_cast<int>(count_),
        cell_size_, static_cast<std::uint32_t>(bucket_count_ - 1U));
    check_cuda(cudaGetLastError(), "launch simulation grid key kernel");
    check_cuda(cub::DeviceRadixSort::SortKeys(
        sort_temp_, sort_temp_bytes_, unsorted_keys_, sorted_keys_,
        static_cast<int>(count_), 0, 64, stream),
        "sort simulation grid keys");
    check_cuda(cub::DeviceScan::ExclusiveSum(
        scan_temp_, scan_temp_bytes_, counts_, offsets_,
        static_cast<int>(bucket_count_), stream),
        "scan simulation grid counts");
    finish_offsets_kernel<<<1, 1, 0, stream>>>(
        offsets_, static_cast<std::uint32_t>(bucket_count_),
        static_cast<std::uint32_t>(count_));
    check_cuda(cudaGetLastError(), "launch simulation grid offset kernel");
}

std::vector<GridEntry> SimulationGrid::download_entries_for_test() const {
    std::vector<std::uint64_t> keys(count_);
    if (count_ != 0U) {
        check_cuda(cudaMemcpy(
            keys.data(), sorted_keys_, count_ * sizeof(std::uint64_t),
            cudaMemcpyDeviceToHost), "download simulation grid entries");
    }
    std::vector<GridEntry> entries;
    entries.reserve(count_);
    for (const std::uint64_t key : keys) {
        entries.push_back({
            static_cast<std::uint32_t>(key >> 32U),
            static_cast<std::uint32_t>(key)});
    }
    return entries;
}

}  // namespace drone::cuda
