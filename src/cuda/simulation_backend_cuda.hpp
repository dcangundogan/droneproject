#pragma once

#include "core/backend.hpp"
#include "core/config.hpp"
#include "sim/physics.hpp"
#include "sim/simulation_backend.hpp"

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

namespace drone {

struct CudaSimulationDiagnostics {
    std::size_t control_launches = 0U;
    std::size_t physics_launches = 0U;
    std::size_t target_uploads = 0U;
    std::size_t speed_uploads = 0U;
    std::size_t transition_uploads = 0U;
    std::size_t obstacle_uploads = 0U;
    std::size_t uploaded_bytes = 0U;
};

class CudaSimulationBackend final : public ISimulationBackend {
public:
    CudaSimulationBackend(
        const SimulationConfig& config, NeighborSearch neighbor_search);
    ~CudaSimulationBackend() override;
    CudaSimulationBackend(const CudaSimulationBackend&) = delete;
    CudaSimulationBackend& operator=(const CudaSimulationBackend&) = delete;

    void reset(const SwarmState& initial_state) override;
    void apply_control_updates(const ControlUpdate& update) override;
    void step(const SimulationStepInput& input) override;
    [[nodiscard]] CompletionResult completion(
        std::span<const std::size_t> indices,
        const CompletionGate& gate,
        bool transition_active) const override;
    [[nodiscard]] const SwarmState* host_state() const noexcept override;
    [[nodiscard]] SwarmState* mutable_host_state() noexcept override;
    [[nodiscard]] SwarmState synchronized_state() const override;
    [[nodiscard]] TransitionPhase transition_phase() const noexcept override;
    void begin_state_readback() override;
    [[nodiscard]] bool state_readback_ready() const noexcept override;
    [[nodiscard]] const SwarmState& finish_state_readback() override;
    [[nodiscard]] const SwarmState* latest_snapshot() const noexcept override;
    [[nodiscard]] std::optional<DeviceSwarmView> device_state()
        const noexcept override;

    void set_speed_limits_for_test(std::span<const float> speed_limits);
    void compute_control_for_test();
    void set_velocity_commands_for_test(const VelocityCommands& commands);
    void run_physics_for_test(float dt, std::size_t substeps);
    void detect_crashes_for_test();
    void advance_transition_for_test();
    [[nodiscard]] TransitionPhase transition_phase_for_test() const noexcept;
    [[nodiscard]] SwarmState download_state_for_test() const;
    [[nodiscard]] std::vector<float>
        download_velocity_commands_for_test() const;
    [[nodiscard]] CudaSimulationDiagnostics diagnostics_for_test() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

[[nodiscard]] std::unique_ptr<CudaSimulationBackend>
make_cuda_simulation_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search);

}  // namespace drone
