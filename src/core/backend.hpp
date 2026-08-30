#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

#include "core/config.hpp"
#include "core/state.hpp"

namespace drone {

// Legacy dispatch threshold derived from the simplified backend workload, not
// from end-to-end Simulation measurements. Crossing it changes execution
// semantics because the current CPU Simulation and CUDA backend paths are not
// semantically unified. Do not treat this value as an end-to-end crossover.
inline constexpr std::size_t gpu_crossover_n = 1250;

enum class BackendKind {
    cpu_parallel,
    cuda,
};

enum class NeighborSearch {
    spatial_grid,
    all_pairs,
};

// Borrowed device-resident state exposed by GPU backends. The renderer treats
// the pointers as opaque unless DRONE_HAS_CUDA is enabled; keeping CUDA headers
// out of this public contract preserves CPU-only builds.
struct DeviceSwarmView {
    const float* positions_xyz = nullptr;
    const float* velocities_xyz = nullptr;
    std::size_t count = 0;
};

struct DroneTelemetry {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float vx = 0.0F;
    float vy = 0.0F;
    float vz = 0.0F;
    float yaw = 0.0F;
    // Native simulation convention: percentages in the inclusive 0..100 range.
    float battery = 100.0F;
    float health = 100.0F;
    bool armed = true;
    bool crashed = false;
    bool battery_health_available = true;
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
    // Optional non-blocking state readback used by low-rate operational
    // telemetry. CPU backends are immediately ready; GPU backends can stage
    // device copies without stalling the render frame.
    //
    // This trio belongs to the simplified P1 benchmark backend and covers only
    // the fields that workload touches. The full model has its own trio of the
    // same names on ISimulationBackend, which stages every parity field into
    // double-buffered pinned memory. The two are not interchangeable; live and
    // headless execution use the ISimulationBackend one.
    virtual void begin_state_readback() const noexcept {}
    [[nodiscard]] virtual bool state_readback_ready() const noexcept {
        return true;
    }
    [[nodiscard]] virtual const SwarmState& finish_state_readback() const noexcept {
        return read_state();
    }
    [[nodiscard]] virtual bool healthy() const noexcept { return true; }
    [[nodiscard]] virtual std::string_view error() const noexcept { return {}; }
    [[nodiscard]] virtual std::optional<DeviceSwarmView> device_state() const noexcept {
        return std::nullopt;
    }
    [[nodiscard]] virtual std::optional<DroneTelemetry> read_drone(
        std::size_t index) const noexcept;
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
