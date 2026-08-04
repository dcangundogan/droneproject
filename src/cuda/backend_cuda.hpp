#pragma once

#include <memory>

#include "core/backend.hpp"
#include "core/config.hpp"

namespace drone {

[[nodiscard]] std::unique_ptr<ISwarmBackend> make_cuda_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search
);

}  // namespace drone
