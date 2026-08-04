#pragma once

#include "cuda/kernels.hpp"

#include <cstddef>
#include <cstdint>

#include <cuda_runtime_api.h>

namespace drone::cuda {

[[nodiscard]] std::size_t spatial_grid_scan_temp_bytes(
    const std::uint32_t* counts, std::uint32_t* offsets,
    std::size_t bucket_count
);

void launch_build_spatial_grid(
    const float* positions, std::size_t count, float cell_size,
    std::size_t bucket_count, std::uint32_t* particle_buckets,
    std::uint32_t* counts, std::uint32_t* offsets,
    std::uint32_t* cursors, std::uint32_t* sorted_indices,
    void* scan_temp_storage, std::size_t scan_temp_bytes,
    cudaStream_t stream = nullptr
);

void launch_swarm_step_grid(
    const float* positions, const float* velocities, float* new_velocities,
    std::size_t count, float cell_size, std::size_t bucket_count,
    const std::uint32_t* counts, const std::uint32_t* offsets,
    const std::uint32_t* sorted_indices,
    const SwarmStepParameters& parameters, cudaStream_t stream = nullptr
);

}  // namespace drone::cuda
