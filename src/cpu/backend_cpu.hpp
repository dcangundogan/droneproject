#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "core/backend.hpp"
#include "core/config.hpp"

namespace drone {

class CpuSwarmBackend final : public ISwarmBackend {
public:
    explicit CpuSwarmBackend(
        const SimulationConfig& config, NeighborSearch neighbor_search
    );

    void reset(std::size_t count) override;
    void build_neighbors() override;
    void compute_control(float dt) override;
    void integrate(float dt) override;
    [[nodiscard]] const SwarmState& read_state() const noexcept override {
        return state_;
    }

private:
    SimulationConfig config_;
    SwarmState state_;
    StateBuffer<float> new_velocity_x_;
    StateBuffer<float> new_velocity_y_;
    StateBuffer<float> new_velocity_z_;
    NeighborSearch neighbor_search_;
    float cell_size_ = 1.0F;
    std::size_t bucket_count_ = 0U;
    bool neighbors_built_ = false;
    std::vector<std::uint32_t> particle_buckets_;
    std::vector<std::uint32_t> cell_counts_;
    std::vector<std::uint32_t> cell_offsets_;
    std::vector<std::uint32_t> cell_cursors_;
    std::vector<std::uint32_t> sorted_indices_;
};

[[nodiscard]] std::unique_ptr<ISwarmBackend> make_cpu_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search
);

}  // namespace drone
