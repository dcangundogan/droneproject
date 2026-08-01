#pragma once

#include <cstddef>
#include <span>

#include "core/state.hpp"

namespace drone {

class ISwarmBackend {
public:
    virtual ~ISwarmBackend() = default;
    virtual void reset(std::size_t count) = 0;
    virtual void build_neighbors() = 0;
    virtual void compute_control(float dt) = 0;
    virtual void integrate(float dt) = 0;
    [[nodiscard]] virtual const SwarmState& read_state() const noexcept = 0;
};

}  // namespace drone
