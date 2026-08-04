#pragma once

#include <cstddef>
#include <memory>
#include <span>
#include <string_view>

#include "core/config.hpp"
#include "core/state.hpp"

namespace drone {

inline constexpr std::size_t gpu_crossover_n = 1250;

enum class BackendKind {
    cpu_parallel,
    cuda,
};

enum class NeighborSearch {
    spatial_grid,
    all_pairs,
};

[[nodiscard]] BackendKind pick_backend(
    std::size_t count, bool cuda_available
);
[[nodiscard]] std::string_view backend_name(BackendKind backend) noexcept;
[[nodiscard]] bool cuda_runtime_available() noexcept;

class ISwarmBackend {
public:
    virtual ~ISwarmBackend() = default;
    virtual void reset(std::size_t count) = 0;
    virtual void build_neighbors() = 0;
    virtual void compute_control(float dt) = 0;
    virtual void integrate(float dt) = 0;
    [[nodiscard]] virtual const SwarmState& read_state() const noexcept = 0;
};

[[nodiscard]] std::unique_ptr<ISwarmBackend> make_backend(
    BackendKind backend, const SimulationConfig& config,
    NeighborSearch neighbor_search = NeighborSearch::spatial_grid
);
[[nodiscard]] std::unique_ptr<ISwarmBackend> make_backend(
    const SimulationConfig& config,
    NeighborSearch neighbor_search = NeighborSearch::spatial_grid
);

}  // namespace drone
