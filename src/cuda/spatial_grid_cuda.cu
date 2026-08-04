#include "cuda/spatial_grid_cuda.hpp"

#include <cstdint>

#include <cub/device/device_scan.cuh>

namespace drone::cuda {
namespace {

constexpr int threads_per_block = 256;

__device__ std::uint32_t hash_cell(
    int x, int y, int z, std::uint32_t bucket_mask
) {
    const auto ux = static_cast<std::uint32_t>(x);
    const auto uy = static_cast<std::uint32_t>(y);
    const auto uz = static_cast<std::uint32_t>(z);
    return (ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U) & bucket_mask;
}

__device__ int cell_coordinate(float value, float cell_size) {
    return __float2int_rd(value / cell_size);
}

__global__ void count_cells_kernel(
    const float* __restrict__ positions,
    std::uint32_t* __restrict__ particle_buckets,
    std::uint32_t* __restrict__ counts,
    int count, float cell_size, std::uint32_t bucket_mask
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;
    const std::uint32_t bucket = hash_cell(
        cell_coordinate(positions[i * 3], cell_size),
        cell_coordinate(positions[i * 3 + 1], cell_size),
        cell_coordinate(positions[i * 3 + 2], cell_size), bucket_mask
    );
    particle_buckets[i] = bucket;
    atomicAdd(&counts[bucket], 1U);
}

__global__ void finish_offsets_kernel(
    std::uint32_t* offsets, std::uint32_t bucket_count, std::uint32_t count
) {
    if (blockIdx.x == 0U && threadIdx.x == 0U) {
        offsets[bucket_count] = count;
    }
}

__global__ void scatter_indices_kernel(
    const std::uint32_t* __restrict__ particle_buckets,
    std::uint32_t* __restrict__ cursors,
    std::uint32_t* __restrict__ sorted_indices,
    int count
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;
    const std::uint32_t bucket = particle_buckets[i];
    const std::uint32_t destination = atomicAdd(&cursors[bucket], 1U);
    sorted_indices[destination] = static_cast<std::uint32_t>(i);
}

struct InteractionSum {
    float separation_x = 0.0F;
    float separation_y = 0.0F;
    float separation_z = 0.0F;
    float cohesion_x = 0.0F;
    float cohesion_y = 0.0F;
    float cohesion_z = 0.0F;
    float alignment_x = 0.0F;
    float alignment_y = 0.0F;
    float alignment_z = 0.0F;
    int cohesion_count = 0;
    int alignment_count = 0;
};

__device__ __forceinline__ void accumulate_interaction(
    const float* positions, const float* velocities,
    int i, int j, float position_x, float position_y, float position_z,
    float separation_radius_squared, float cohesion_radius_squared,
    float alignment_radius_squared, InteractionSum& sum
) {
    if (j == i) return;
    const float dx = position_x - positions[j * 3];
    const float dy = position_y - positions[j * 3 + 1];
    const float dz = position_z - positions[j * 3 + 2];
    const float distance_squared = dx * dx + dy * dy + dz * dz;
    if (distance_squared < separation_radius_squared &&
        distance_squared > 1.0e-12F) {
        const float inverse = rsqrtf(distance_squared) / distance_squared;
        sum.separation_x += dx * inverse;
        sum.separation_y += dy * inverse;
        sum.separation_z += dz * inverse;
    }
    if (distance_squared < cohesion_radius_squared) {
        sum.cohesion_x += positions[j * 3];
        sum.cohesion_y += positions[j * 3 + 1];
        sum.cohesion_z += positions[j * 3 + 2];
        ++sum.cohesion_count;
    }
    if (distance_squared < alignment_radius_squared) {
        sum.alignment_x += velocities[j * 3];
        sum.alignment_y += velocities[j * 3 + 1];
        sum.alignment_z += velocities[j * 3 + 2];
        ++sum.alignment_count;
    }
}

__global__ void swarm_step_grid_kernel(
    const float* __restrict__ positions,
    const float* __restrict__ velocities,
    float* __restrict__ new_velocities,
    const std::uint32_t* __restrict__ offsets,
    const std::uint32_t* __restrict__ sorted_indices,
    int count, float cell_size, std::uint32_t bucket_mask,
    float separation_radius_squared,
    float cohesion_radius_squared,
    float alignment_radius_squared,
    float separation_weight,
    float cohesion_weight,
    float alignment_weight,
    float target_weight,
    float dt,
    float maximum_velocity,
    float target_x,
    float target_y,
    float target_z
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) return;

    const float position_x = positions[i * 3];
    const float position_y = positions[i * 3 + 1];
    const float position_z = positions[i * 3 + 2];
    const float velocity_x = velocities[i * 3];
    const float velocity_y = velocities[i * 3 + 1];
    const float velocity_z = velocities[i * 3 + 2];
    const int cell_x = cell_coordinate(position_x, cell_size);
    const int cell_y = cell_coordinate(position_y, cell_size);
    const int cell_z = cell_coordinate(position_z, cell_size);

    InteractionSum sum;
    std::uint32_t visited_buckets[27];
    int visited_count = 0;

    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const std::uint32_t bucket = hash_cell(
                    cell_x + dx, cell_y + dy, cell_z + dz, bucket_mask
                );
                bool duplicate = false;
                for (int seen = 0; seen < visited_count; ++seen) {
                    duplicate = duplicate || visited_buckets[seen] == bucket;
                }
                if (duplicate) continue;
                visited_buckets[visited_count++] = bucket;
            }
        }
    }

    std::uint32_t candidate_count = 0U;
    for (int bucket_index = 0; bucket_index < visited_count; ++bucket_index) {
        const std::uint32_t bucket = visited_buckets[bucket_index];
        candidate_count += offsets[bucket + 1U] - offsets[bucket];
    }
    if (candidate_count > static_cast<std::uint32_t>(count / 2)) {
        for (int j = 0; j < count; ++j) {
            accumulate_interaction(
                positions, velocities, i, j,
                position_x, position_y, position_z,
                separation_radius_squared, cohesion_radius_squared,
                alignment_radius_squared, sum
            );
        }
    } else {
        for (int bucket_index = 0; bucket_index < visited_count; ++bucket_index) {
            const std::uint32_t bucket = visited_buckets[bucket_index];
            for (std::uint32_t slot = offsets[bucket];
                 slot < offsets[bucket + 1U]; ++slot) {
                accumulate_interaction(
                    positions, velocities, i,
                    static_cast<int>(sorted_indices[slot]),
                    position_x, position_y, position_z,
                    separation_radius_squared, cohesion_radius_squared,
                    alignment_radius_squared, sum
                );
            }
        }
    }

    if (sum.cohesion_count > 0) {
        const float inverse = 1.0F / static_cast<float>(sum.cohesion_count);
        sum.cohesion_x = sum.cohesion_x * inverse - position_x;
        sum.cohesion_y = sum.cohesion_y * inverse - position_y;
        sum.cohesion_z = sum.cohesion_z * inverse - position_z;
    }
    if (sum.alignment_count > 0) {
        const float inverse = 1.0F / static_cast<float>(sum.alignment_count);
        sum.alignment_x *= inverse;
        sum.alignment_y *= inverse;
        sum.alignment_z *= inverse;
    }

    float new_x = velocity_x + dt * (
        separation_weight * sum.separation_x + cohesion_weight * sum.cohesion_x +
        alignment_weight * sum.alignment_x + target_weight * (target_x - position_x)
    );
    float new_y = velocity_y + dt * (
        separation_weight * sum.separation_y + cohesion_weight * sum.cohesion_y +
        alignment_weight * sum.alignment_y + target_weight * (target_y - position_y)
    );
    float new_z = velocity_z + dt * (
        separation_weight * sum.separation_z + cohesion_weight * sum.cohesion_z +
        alignment_weight * sum.alignment_z + target_weight * (target_z - position_z)
    );
    const float speed_squared = new_x * new_x + new_y * new_y + new_z * new_z;
    if (speed_squared > maximum_velocity * maximum_velocity &&
        speed_squared > 0.0F) {
        const float scale = maximum_velocity * rsqrtf(speed_squared);
        new_x *= scale;
        new_y *= scale;
        new_z *= scale;
    }
    new_velocities[i * 3] = new_x;
    new_velocities[i * 3 + 1] = new_y;
    new_velocities[i * 3 + 2] = new_z;
}

int block_count(std::size_t count) {
    return static_cast<int>((count + threads_per_block - 1U) / threads_per_block);
}

}  // namespace

std::size_t spatial_grid_scan_temp_bytes(
    const std::uint32_t* counts, std::uint32_t* offsets,
    std::size_t bucket_count
) {
    std::size_t bytes = 0U;
    cub::DeviceScan::ExclusiveSum(
        nullptr, bytes, counts, offsets, static_cast<int>(bucket_count)
    );
    return bytes;
}

void launch_build_spatial_grid(
    const float* positions, std::size_t count, float cell_size,
    std::size_t bucket_count, std::uint32_t* particle_buckets,
    std::uint32_t* counts, std::uint32_t* offsets,
    std::uint32_t* cursors, std::uint32_t* sorted_indices,
    void* scan_temp_storage, std::size_t scan_temp_bytes, cudaStream_t stream
) {
    if (count == 0U) return;
    cudaMemsetAsync(counts, 0, bucket_count * sizeof(std::uint32_t), stream);
    count_cells_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        positions, particle_buckets, counts, static_cast<int>(count), cell_size,
        static_cast<std::uint32_t>(bucket_count - 1U)
    );
    cub::DeviceScan::ExclusiveSum(
        scan_temp_storage, scan_temp_bytes, counts, offsets,
        static_cast<int>(bucket_count), stream
    );
    finish_offsets_kernel<<<1, 1, 0, stream>>>(
        offsets, static_cast<std::uint32_t>(bucket_count),
        static_cast<std::uint32_t>(count)
    );
    cudaMemcpyAsync(
        cursors, offsets, bucket_count * sizeof(std::uint32_t),
        cudaMemcpyDeviceToDevice, stream
    );
    scatter_indices_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        particle_buckets, cursors, sorted_indices, static_cast<int>(count)
    );
}

void launch_swarm_step_grid(
    const float* positions, const float* velocities, float* new_velocities,
    std::size_t count, float cell_size, std::size_t bucket_count,
    const std::uint32_t*, const std::uint32_t* offsets,
    const std::uint32_t* sorted_indices,
    const SwarmStepParameters& parameters, cudaStream_t stream
) {
    if (count == 0U) return;
    swarm_step_grid_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        positions, velocities, new_velocities, offsets, sorted_indices,
        static_cast<int>(count), cell_size,
        static_cast<std::uint32_t>(bucket_count - 1U),
        parameters.separation_radius * parameters.separation_radius,
        parameters.cohesion_radius * parameters.cohesion_radius,
        parameters.alignment_radius * parameters.alignment_radius,
        parameters.separation_weight, parameters.cohesion_weight,
        parameters.alignment_weight, parameters.target_weight,
        parameters.dt, parameters.maximum_velocity,
        parameters.target_x, parameters.target_y, parameters.target_z
    );
}

}  // namespace drone::cuda
