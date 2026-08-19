#include "sim/spatial_grid.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>

namespace drone {

void SpatialGridCpu::reset(std::size_t count, float cell_size) {
    cell_size_ = cell_size;
    bucket_count_ = std::bit_ceil(std::max<std::size_t>(64U, count * 2U));
    particle_buckets_.assign(count, 0U);
    counts_.assign(bucket_count_, 0U);
    offsets_.assign(bucket_count_ + 1U, 0U);
    cursors_.assign(bucket_count_, 0U);
    indices_.assign(count, 0U);
    visit_stamps_.assign(bucket_count_, 0U);
    visit_epoch_ = 0U;
}

int SpatialGridCpu::cell_coordinate(float value, float cell_size) const noexcept {
    return static_cast<int>(std::floor(value / cell_size));
}

std::uint32_t SpatialGridCpu::hash_cell(int x, int y, int z) const noexcept {
    const auto ux = static_cast<std::uint32_t>(x);
    const auto uy = static_cast<std::uint32_t>(y);
    const auto uz = static_cast<std::uint32_t>(z);
    return (ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U) &
        static_cast<std::uint32_t>(bucket_count_ - 1U);
}

void SpatialGridCpu::build(const SwarmState& state) noexcept {
    std::fill(counts_.begin(), counts_.end(), 0U);
#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (std::int64_t signed_i = 0;
         signed_i < static_cast<std::int64_t>(state.size()); ++signed_i) {
        const auto i = static_cast<std::size_t>(signed_i);
        const std::uint32_t bucket = hash_cell(
            cell_coordinate(state.x[i], cell_size_),
            cell_coordinate(state.y[i], cell_size_),
            cell_coordinate(state.z[i], cell_size_)
        );
        particle_buckets_[i] = bucket;
#ifdef _OPENMP
#pragma omp atomic
#endif
        ++counts_[bucket];
    }
    offsets_[0] = 0U;
    for (std::size_t bucket = 0; bucket < bucket_count_; ++bucket) {
        offsets_[bucket + 1U] = offsets_[bucket] + counts_[bucket];
        cursors_[bucket] = offsets_[bucket];
    }
    for (std::size_t i = 0; i < state.size(); ++i) {
        const std::uint32_t bucket = particle_buckets_[i];
        indices_[cursors_[bucket]++] = static_cast<std::uint32_t>(i);
    }
}

void SpatialGridCpu::build_serial(const SwarmState& state) noexcept {
    std::fill(counts_.begin(), counts_.end(), 0U);
    for (std::size_t i = 0; i < state.size(); ++i) {
        const std::uint32_t bucket = hash_cell(
            cell_coordinate(state.x[i], cell_size_),
            cell_coordinate(state.y[i], cell_size_),
            cell_coordinate(state.z[i], cell_size_));
        particle_buckets_[i] = bucket;
        ++counts_[bucket];
    }
    offsets_[0] = 0U;
    for (std::size_t bucket = 0; bucket < bucket_count_; ++bucket) {
        offsets_[bucket + 1U] = offsets_[bucket] + counts_[bucket];
        cursors_[bucket] = offsets_[bucket];
    }
    for (std::size_t i = 0; i < state.size(); ++i) {
        const std::uint32_t bucket = particle_buckets_[i];
        indices_[cursors_[bucket]++] = static_cast<std::uint32_t>(i);
    }
}

}  // namespace drone
