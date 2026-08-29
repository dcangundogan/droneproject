#include "cpu/backend_cpu.hpp"
#include "core/benchmark_workload.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>

namespace drone {
namespace {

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
    std::uint32_t cohesion_count = 0U;
    std::uint32_t alignment_count = 0U;
};

int cell_coordinate(float value, float cell_size) {
    return static_cast<int>(std::floor(value / cell_size));
}

std::uint32_t hash_cell(int x, int y, int z, std::size_t bucket_count) {
    const auto ux = static_cast<std::uint32_t>(x);
    const auto uy = static_cast<std::uint32_t>(y);
    const auto uz = static_cast<std::uint32_t>(z);
    const std::uint32_t mixed =
        ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U;
    return mixed & static_cast<std::uint32_t>(bucket_count - 1U);
}

void accumulate_interaction(
    const SwarmState& state, std::size_t i, std::size_t j,
    float separation_radius_squared, float neighborhood_radius_squared,
    InteractionSum& sum
) {
    if (i == j) return;
    const float dx = state.x[i] - state.x[j];
    const float dy = state.y[i] - state.y[j];
    const float dz = state.z[i] - state.z[j];
    const float distance_squared = dx * dx + dy * dy + dz * dz;
    if (distance_squared < separation_radius_squared &&
        distance_squared > 1.0e-12F) {
        const float inverse = 1.0F /
            (std::sqrt(distance_squared) * distance_squared);
        sum.separation_x += dx * inverse;
        sum.separation_y += dy * inverse;
        sum.separation_z += dz * inverse;
    }
    if (distance_squared < neighborhood_radius_squared) {
        sum.cohesion_x += state.x[j];
        sum.cohesion_y += state.y[j];
        sum.cohesion_z += state.z[j];
        sum.alignment_x += state.vx[j];
        sum.alignment_y += state.vy[j];
        sum.alignment_z += state.vz[j];
        ++sum.cohesion_count;
        ++sum.alignment_count;
    }
}

}  // namespace

CpuSwarmBackend::CpuSwarmBackend(
    const SimulationConfig& config, NeighborSearch neighbor_search
) : config_(config), neighbor_search_(neighbor_search) {
    reset(config.num_drones);
}

void CpuSwarmBackend::reset(std::size_t count) {
    if (count > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("CPU spatial grid supports at most UINT32_MAX drones");
    }
    config_.num_drones = count;
    state_ = SwarmState{};
    state_.resize(count);
    new_velocity_x_.assign(count, 0.0F);
    new_velocity_y_.assign(count, 0.0F);
    new_velocity_z_.assign(count, 0.0F);
    initialize_benchmark_workload(state_, config_.benchmark_seed);

    cell_size_ = std::max(
        config_.avoidance_radius, config_.collision_radius * 2.0F
    );
    const std::size_t desired_buckets = std::max<std::size_t>(64U, count * 2U);
    bucket_count_ = std::bit_ceil(desired_buckets);
    particle_buckets_.assign(count, 0U);
    cell_counts_.assign(bucket_count_, 0U);
    cell_offsets_.assign(bucket_count_ + 1U, 0U);
    cell_cursors_.assign(bucket_count_, 0U);
    sorted_indices_.assign(count, 0U);
    neighbors_built_ = false;
}

void CpuSwarmBackend::build_neighbors() {
    if (neighbor_search_ == NeighborSearch::all_pairs) return;
    std::fill(cell_counts_.begin(), cell_counts_.end(), 0U);

#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (std::int64_t signed_i = 0;
         signed_i < static_cast<std::int64_t>(state_.size()); ++signed_i) {
        const auto i = static_cast<std::size_t>(signed_i);
        const std::uint32_t bucket = hash_cell(
            cell_coordinate(state_.x[i], cell_size_),
            cell_coordinate(state_.y[i], cell_size_),
            cell_coordinate(state_.z[i], cell_size_), bucket_count_
        );
        particle_buckets_[i] = bucket;
#ifdef _OPENMP
#pragma omp atomic
#endif
        ++cell_counts_[bucket];
    }

    cell_offsets_[0] = 0U;
    for (std::size_t bucket = 0; bucket < bucket_count_; ++bucket) {
        cell_offsets_[bucket + 1U] =
            cell_offsets_[bucket] + cell_counts_[bucket];
        cell_cursors_[bucket] = cell_offsets_[bucket];
    }
    // Ascending input order makes every bucket deterministic even though the
    // counting pass is parallel.
    for (std::size_t i = 0; i < state_.size(); ++i) {
        const std::uint32_t bucket = particle_buckets_[i];
        sorted_indices_[cell_cursors_[bucket]++] = static_cast<std::uint32_t>(i);
    }
    neighbors_built_ = true;
}

void CpuSwarmBackend::compute_control(float dt) {
    if (neighbor_search_ == NeighborSearch::spatial_grid && !neighbors_built_) {
        build_neighbors();
    }
    constexpr float separation_weight = 1.0F;
    constexpr float cohesion_weight = 0.05F;
    constexpr float alignment_weight = 0.05F;
    constexpr float target_weight = 0.1F;
    const float separation_radius_squared =
        config_.collision_radius * config_.collision_radius;
    const float neighborhood_radius_squared =
        config_.avoidance_radius * config_.avoidance_radius;

    const auto compute_one = [&](std::size_t i) {
        InteractionSum sum;
        if (neighbor_search_ == NeighborSearch::all_pairs) {
            for (std::size_t j = 0; j < state_.size(); ++j) {
                accumulate_interaction(
                    state_, i, j, separation_radius_squared,
                    neighborhood_radius_squared, sum
                );
            }
        } else {
            const int cell_x = cell_coordinate(state_.x[i], cell_size_);
            const int cell_y = cell_coordinate(state_.y[i], cell_size_);
            const int cell_z = cell_coordinate(state_.z[i], cell_size_);
            std::array<std::uint32_t, 27> visited_buckets{};
            std::size_t visited_count = 0U;
            for (int dz = -1; dz <= 1; ++dz) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const std::uint32_t bucket = hash_cell(
                            cell_x + dx, cell_y + dy, cell_z + dz,
                            bucket_count_
                        );
                        bool duplicate = false;
                        for (std::size_t seen = 0; seen < visited_count; ++seen) {
                            duplicate = duplicate ||
                                visited_buckets[seen] == bucket;
                        }
                        if (duplicate) continue;
                        visited_buckets[visited_count++] = bucket;
                        for (std::uint32_t slot = cell_offsets_[bucket];
                             slot < cell_offsets_[bucket + 1U]; ++slot) {
                            accumulate_interaction(
                                state_, i, sorted_indices_[slot],
                                separation_radius_squared,
                                neighborhood_radius_squared, sum
                            );
                        }
                    }
                }
            }
        }

        if (sum.cohesion_count > 0U) {
            const float inverse = 1.0F /
                static_cast<float>(sum.cohesion_count);
            sum.cohesion_x = sum.cohesion_x * inverse - state_.x[i];
            sum.cohesion_y = sum.cohesion_y * inverse - state_.y[i];
            sum.cohesion_z = sum.cohesion_z * inverse - state_.z[i];
        }
        if (sum.alignment_count > 0U) {
            const float inverse = 1.0F /
                static_cast<float>(sum.alignment_count);
            sum.alignment_x *= inverse;
            sum.alignment_y *= inverse;
            sum.alignment_z *= inverse;
        }
        float velocity_x = state_.vx[i] + dt * (
            separation_weight * sum.separation_x +
            cohesion_weight * sum.cohesion_x +
            alignment_weight * sum.alignment_x - target_weight * state_.x[i]
        );
        float velocity_y = state_.vy[i] + dt * (
            separation_weight * sum.separation_y +
            cohesion_weight * sum.cohesion_y +
            alignment_weight * sum.alignment_y - target_weight * state_.y[i]
        );
        float velocity_z = state_.vz[i] + dt * (
            separation_weight * sum.separation_z +
            cohesion_weight * sum.cohesion_z +
            alignment_weight * sum.alignment_z - target_weight * state_.z[i]
        );
        const float speed_squared = velocity_x * velocity_x +
            velocity_y * velocity_y + velocity_z * velocity_z;
        if (speed_squared > config_.max_velocity_xy * config_.max_velocity_xy &&
            speed_squared > 0.0F) {
            const float scale = config_.max_velocity_xy /
                std::sqrt(speed_squared);
            velocity_x *= scale;
            velocity_y *= scale;
            velocity_z *= scale;
        }
        new_velocity_x_[i] = velocity_x;
        new_velocity_y_[i] = velocity_y;
        new_velocity_z_[i] = velocity_z;
    };

#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (std::int64_t signed_i = 0;
         signed_i < static_cast<std::int64_t>(state_.size()); ++signed_i) {
        compute_one(static_cast<std::size_t>(signed_i));
    }
}

void CpuSwarmBackend::integrate(float dt) {
#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (std::int64_t signed_i = 0;
         signed_i < static_cast<std::int64_t>(state_.size()); ++signed_i) {
        const auto i = static_cast<std::size_t>(signed_i);
        state_.vx[i] = new_velocity_x_[i];
        state_.vy[i] = new_velocity_y_[i];
        state_.vz[i] = new_velocity_z_[i];
        state_.x[i] += dt * state_.vx[i];
        state_.y[i] += dt * state_.vy[i];
        state_.z[i] += dt * state_.vz[i];
    }
    neighbors_built_ = false;
}

std::unique_ptr<ISwarmBackend> make_cpu_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search
) {
    return std::make_unique<CpuSwarmBackend>(config, neighbor_search);
}

}  // namespace drone
