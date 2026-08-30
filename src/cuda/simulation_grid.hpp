#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <cuda_runtime_api.h>

namespace drone::cuda {

struct GridEntry {
    std::uint32_t bucket = 0U;
    std::uint32_t index = 0U;
    bool operator==(const GridEntry&) const = default;
};

class SimulationGrid {
public:
    SimulationGrid(std::size_t count, float cell_size);
    ~SimulationGrid();
    SimulationGrid(const SimulationGrid&) = delete;
    SimulationGrid& operator=(const SimulationGrid&) = delete;

    void reset(std::size_t count, float cell_size);
    void build(const float* device_positions, cudaStream_t stream = nullptr);

    [[nodiscard]] std::size_t count() const noexcept { return count_; }
    [[nodiscard]] std::size_t bucket_count() const noexcept { return bucket_count_; }
    [[nodiscard]] float cell_size() const noexcept { return cell_size_; }
    [[nodiscard]] const std::uint64_t* sorted_keys() const noexcept {
        return sorted_keys_;
    }
    [[nodiscard]] const std::uint32_t* offsets() const noexcept {
        return offsets_;
    }
    [[nodiscard]] std::vector<GridEntry> download_entries_for_test() const;

private:
    void release() noexcept;

    std::size_t count_ = 0U;
    std::size_t bucket_count_ = 0U;
    float cell_size_ = 1.0F;
    std::uint64_t* unsorted_keys_ = nullptr;
    std::uint64_t* sorted_keys_ = nullptr;
    std::uint32_t* counts_ = nullptr;
    std::uint32_t* offsets_ = nullptr;
    void* sort_temp_ = nullptr;
    std::size_t sort_temp_bytes_ = 0U;
    void* scan_temp_ = nullptr;
    std::size_t scan_temp_bytes_ = 0U;
};

}  // namespace drone::cuda
