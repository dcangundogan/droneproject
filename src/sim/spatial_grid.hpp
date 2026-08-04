#pragma once

#include "core/state.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace drone {

class SpatialGridCpu {
public:
    SpatialGridCpu() = default;
    SpatialGridCpu(std::size_t count, float cell_size) { reset(count, cell_size); }

    void reset(std::size_t count, float cell_size);
    void build(const SwarmState& state) noexcept;

    template <typename Function>
    void for_each_candidate(
        const SwarmState& state, std::size_t index, Function&& function
    ) const {
        const int cell_x = cell_coordinate(state.x[index], cell_size_);
        const int cell_y = cell_coordinate(state.y[index], cell_size_);
        const int cell_z = cell_coordinate(state.z[index], cell_size_);
        std::array<std::uint32_t, 27> visited{};
        std::size_t visited_count = 0U;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const std::uint32_t bucket = hash_cell(
                        cell_x + dx, cell_y + dy, cell_z + dz
                    );
                    bool duplicate = false;
                    for (std::size_t seen = 0; seen < visited_count; ++seen) {
                        duplicate = duplicate || visited[seen] == bucket;
                    }
                    if (duplicate) continue;
                    visited[visited_count++] = bucket;
                    for (std::uint32_t slot = offsets_[bucket];
                         slot < offsets_[bucket + 1U]; ++slot) {
                        function(static_cast<std::size_t>(indices_[slot]));
                    }
                }
            }
        }
    }

private:
    [[nodiscard]] int cell_coordinate(float value, float cell_size) const noexcept;
    [[nodiscard]] std::uint32_t hash_cell(int x, int y, int z) const noexcept;

    float cell_size_ = 1.0F;
    std::size_t bucket_count_ = 64U;
    std::vector<std::uint32_t> particle_buckets_;
    std::vector<std::uint32_t> counts_;
    std::vector<std::uint32_t> offsets_;
    std::vector<std::uint32_t> cursors_;
    std::vector<std::uint32_t> indices_;
};

}  // namespace drone
