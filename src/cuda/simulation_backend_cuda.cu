#include "cuda/simulation_backend_cuda.hpp"

#include "cuda/simulation_grid.hpp"
#include "cuda/simulation_kernels.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cuda_runtime_api.h>

namespace drone {
namespace {

void check_cuda(cudaError_t result, const char* operation) {
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string(operation) + ": " + cudaGetErrorString(result));
    }
}

template <typename T>
void allocate_device(T*& pointer, std::size_t count, const char* operation) {
    pointer = nullptr;
    if (count == 0U) return;
    check_cuda(cudaMalloc(
        reinterpret_cast<void**>(&pointer), count * sizeof(T)), operation);
}

template <typename T>
void upload_device(
    T* destination, const T* source, std::size_t count,
    const char* operation) {
    if (count == 0U) return;
    check_cuda(cudaMemcpy(
        destination, source, count * sizeof(T), cudaMemcpyHostToDevice),
        operation);
}

template <typename T>
void download_device(
    T* destination, const T* source, std::size_t count,
    const char* operation) {
    if (count == 0U) return;
    check_cuda(cudaMemcpy(
        destination, source, count * sizeof(T), cudaMemcpyDeviceToHost),
        operation);
}

std::vector<float> pack_xyz(
    const StateBuffer<float>& x,
    const StateBuffer<float>& y,
    const StateBuffer<float>& z) {
    std::vector<float> packed(x.size() * 3U);
    for (std::size_t i = 0; i < x.size(); ++i) {
        packed[i * 3U] = x[i];
        packed[i * 3U + 1U] = y[i];
        packed[i * 3U + 2U] = z[i];
    }
    return packed;
}

}  // namespace

struct CudaSimulationBackend::Impl {
    explicit Impl(
        const SimulationConfig& config_value, NeighborSearch search_value)
        : config(config_value), search(search_value) {}

    ~Impl() { release(); }

    void release() noexcept {
        cudaFree(positions);
        cudaFree(velocities);
        cudaFree(targets);
        cudaFree(velocity_commands);
        cudaFree(speed_limits);
        cudaFree(roll);
        cudaFree(pitch);
        cudaFree(yaw);
        cudaFree(motors);
        cudaFree(battery);
        cudaFree(health);
        cudaFree(armed);
        cudaFree(crashed);
        cudaFree(home);
        cudaFree(cruise_altitudes);
        cudaFree(phase2_targets);
        cudaFree(final_targets);
        cudaFree(transition_layers);
        cudaFree(crash_candidates);
        positions = nullptr;
        velocities = nullptr;
        targets = nullptr;
        velocity_commands = nullptr;
        speed_limits = nullptr;
        roll = nullptr;
        pitch = nullptr;
        yaw = nullptr;
        motors = nullptr;
        battery = nullptr;
        health = nullptr;
        armed = nullptr;
        crashed = nullptr;
        home = nullptr;
        cruise_altitudes = nullptr;
        phase2_targets = nullptr;
        final_targets = nullptr;
        transition_layers = nullptr;
        crash_candidates = nullptr;
        grid.reset();
    }

    void reset(const SwarmState& initial_state) {
        release();
        if (initial_state.size() >
            static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            throw std::length_error(
                "CUDA simulation backend supports at most INT_MAX drones");
        }
        config.num_drones = initial_state.size();
        host_initial_state = initial_state;
        const std::size_t count = config.num_drones;
        allocate_device(positions, count * 3U, "cudaMalloc simulation positions");
        allocate_device(velocities, count * 3U, "cudaMalloc simulation velocities");
        allocate_device(targets, count * 3U, "cudaMalloc simulation targets");
        allocate_device(
            velocity_commands, count * 3U,
            "cudaMalloc simulation velocity commands");
        allocate_device(speed_limits, count, "cudaMalloc simulation speed limits");
        allocate_device(roll, count, "cudaMalloc simulation roll");
        allocate_device(pitch, count, "cudaMalloc simulation pitch");
        allocate_device(yaw, count, "cudaMalloc simulation yaw");
        allocate_device(motors, count * 4U, "cudaMalloc simulation motors");
        allocate_device(battery, count, "cudaMalloc simulation battery");
        allocate_device(health, count, "cudaMalloc simulation health");
        allocate_device(armed, count, "cudaMalloc simulation armed");
        allocate_device(crashed, count, "cudaMalloc simulation crashed");
        allocate_device(home, count * 3U, "cudaMalloc simulation home");
        allocate_device(
            cruise_altitudes, count, "cudaMalloc simulation cruise altitudes");
        allocate_device(
            phase2_targets, count * 3U, "cudaMalloc simulation phase2 targets");
        allocate_device(
            final_targets, count * 3U, "cudaMalloc simulation final targets");
        allocate_device(
            transition_layers, count, "cudaMalloc simulation transition layers");
        allocate_device(
            crash_candidates, count, "cudaMalloc simulation crash candidates");

        const auto packed_positions = pack_xyz(
            initial_state.x, initial_state.y, initial_state.z);
        const auto packed_velocities = pack_xyz(
            initial_state.vx, initial_state.vy, initial_state.vz);
        const auto packed_targets = pack_xyz(
            initial_state.target_x, initial_state.target_y,
            initial_state.target_z);
        upload_device(
            positions, packed_positions.data(), packed_positions.size(),
            "upload simulation positions");
        upload_device(
            velocities, packed_velocities.data(), packed_velocities.size(),
            "upload simulation velocities");
        upload_device(
            targets, packed_targets.data(), packed_targets.size(),
            "upload simulation targets");
        upload_device(roll, initial_state.roll.data(), count, "upload simulation roll");
        upload_device(pitch, initial_state.pitch.data(), count, "upload simulation pitch");
        upload_device(yaw, initial_state.yaw.data(), count, "upload simulation yaw");
        std::vector<float> packed_motors(count * 4U);
        for (std::size_t i = 0; i < count; ++i) {
            packed_motors[i * 4U] = initial_state.motor_0[i];
            packed_motors[i * 4U + 1U] = initial_state.motor_1[i];
            packed_motors[i * 4U + 2U] = initial_state.motor_2[i];
            packed_motors[i * 4U + 3U] = initial_state.motor_3[i];
        }
        upload_device(
            motors, packed_motors.data(), packed_motors.size(),
            "upload simulation motors");
        upload_device(
            battery, initial_state.battery.data(), count,
            "upload simulation battery");
        upload_device(
            health, initial_state.health.data(), count,
            "upload simulation health");
        upload_device(
            armed, initial_state.armed.data(), count,
            "upload simulation armed");
        upload_device(
            crashed, initial_state.crashed.data(), count,
            "upload simulation crashed");
        upload_device(
            home, packed_positions.data(), packed_positions.size(),
            "upload simulation home");

        host_speed_limits.assign(count, config.max_velocity_xy);
        host_cruise_altitudes.assign(
            initial_state.target_z.begin(), initial_state.target_z.end());
        upload_device(
            speed_limits, host_speed_limits.data(), count,
            "upload simulation speed limits");
        upload_device(
            cruise_altitudes, host_cruise_altitudes.data(), count,
            "upload simulation cruise altitudes");
        if (count != 0U) {
            check_cuda(cudaMemset(
                velocity_commands, 0, count * 3U * sizeof(float)),
                "clear simulation velocity commands");
            check_cuda(cudaMemset(
                phase2_targets, 0, count * 3U * sizeof(float)),
                "clear simulation phase2 targets");
            check_cuda(cudaMemset(
                final_targets, 0, count * 3U * sizeof(float)),
                "clear simulation final targets");
            check_cuda(cudaMemset(
                transition_layers, 0, count * sizeof(unsigned char)),
                "clear simulation transition layers");
            check_cuda(cudaMemset(
                crash_candidates, 0, count * sizeof(unsigned char)),
                "clear simulation crash candidates");
        }
        grid = std::make_unique<cuda::SimulationGrid>(
            count, std::max(
                config.avoidance_radius, config.collision_radius * 2.0F));
        diagnostics = {};
    }

    void upload_speed_limits(std::span<const float> values) {
        if (values.empty()) {
            std::fill(
                host_speed_limits.begin(), host_speed_limits.end(),
                config.max_velocity_xy);
        } else {
            if (values.size() != config.num_drones) {
                throw std::invalid_argument(
                    "CUDA simulation speed-limit count mismatch");
            }
            host_speed_limits.assign(values.begin(), values.end());
        }
        upload_device(
            speed_limits, host_speed_limits.data(), host_speed_limits.size(),
            "upload simulation speed limits");
    }

    void compute_control() {
        if (search == NeighborSearch::spatial_grid && grid != nullptr) {
            grid->build(positions);
        }
        cuda::ControllerLaunch launch;
        launch.buffers = {
            positions, velocities, targets, speed_limits, velocity_commands};
        launch.count = config.num_drones;
        launch.config = config;
        launch.use_grid = search == NeighborSearch::spatial_grid;
        if (launch.use_grid) {
            launch.cell_size = grid->cell_size();
            launch.bucket_count = grid->bucket_count();
            launch.grid_offsets = grid->offsets();
            launch.sorted_grid_keys = grid->sorted_keys();
        }
        cuda::launch_simulation_controller(launch);
        check_cuda(cudaGetLastError(), "launch full-model simulation controller");
        ++diagnostics.control_launches;
    }

    void run_physics(float dt, std::size_t substeps) {
        cuda::PhysicsLaunch launch;
        launch.positions = positions;
        launch.velocities = velocities;
        launch.roll = roll;
        launch.pitch = pitch;
        launch.motors = motors;
        launch.battery = battery;
        launch.armed = armed;
        launch.velocity_commands = velocity_commands;
        launch.count = config.num_drones;
        launch.config = config;
        launch.dt = dt;
        for (std::size_t substep = 0; substep < substeps; ++substep) {
            cuda::launch_reduced_order_physics(launch);
            check_cuda(cudaGetLastError(), "launch CUDA physics substep");
            ++diagnostics.physics_launches;
        }
    }

    [[nodiscard]] SwarmState download_state() const {
        const std::size_t count = config.num_drones;
        SwarmState result;
        result.resize(count);
        std::vector<float> packed_positions(count * 3U);
        std::vector<float> packed_velocities(count * 3U);
        std::vector<float> packed_targets(count * 3U);
        std::vector<float> packed_motors(count * 4U);
        download_device(
            packed_positions.data(), positions, packed_positions.size(),
            "download simulation positions");
        download_device(
            packed_velocities.data(), velocities, packed_velocities.size(),
            "download simulation velocities");
        download_device(
            packed_targets.data(), targets, packed_targets.size(),
            "download simulation targets");
        download_device(
            packed_motors.data(), motors, packed_motors.size(),
            "download simulation motors");
        for (std::size_t i = 0; i < count; ++i) {
            result.x[i] = packed_positions[i * 3U];
            result.y[i] = packed_positions[i * 3U + 1U];
            result.z[i] = packed_positions[i * 3U + 2U];
            result.vx[i] = packed_velocities[i * 3U];
            result.vy[i] = packed_velocities[i * 3U + 1U];
            result.vz[i] = packed_velocities[i * 3U + 2U];
            result.target_x[i] = packed_targets[i * 3U];
            result.target_y[i] = packed_targets[i * 3U + 1U];
            result.target_z[i] = packed_targets[i * 3U + 2U];
            result.motor_0[i] = packed_motors[i * 4U];
            result.motor_1[i] = packed_motors[i * 4U + 1U];
            result.motor_2[i] = packed_motors[i * 4U + 2U];
            result.motor_3[i] = packed_motors[i * 4U + 3U];
        }
        download_device(result.roll.data(), roll, count, "download simulation roll");
        download_device(result.pitch.data(), pitch, count, "download simulation pitch");
        download_device(result.yaw.data(), yaw, count, "download simulation yaw");
        download_device(
            result.battery.data(), battery, count, "download simulation battery");
        download_device(
            result.health.data(), health, count, "download simulation health");
        download_device(result.armed.data(), armed, count, "download simulation armed");
        download_device(
            result.crashed.data(), crashed, count, "download simulation crashed");
        return result;
    }

    SimulationConfig config;
    NeighborSearch search;
    SwarmState host_initial_state;
    std::vector<float> host_speed_limits;
    std::vector<float> host_cruise_altitudes;
    std::unique_ptr<cuda::SimulationGrid> grid;
    CudaSimulationDiagnostics diagnostics;
    float* positions = nullptr;
    float* velocities = nullptr;
    float* targets = nullptr;
    float* velocity_commands = nullptr;
    float* speed_limits = nullptr;
    float* roll = nullptr;
    float* pitch = nullptr;
    float* yaw = nullptr;
    float* motors = nullptr;
    float* battery = nullptr;
    float* health = nullptr;
    unsigned char* armed = nullptr;
    unsigned char* crashed = nullptr;
    float* home = nullptr;
    float* cruise_altitudes = nullptr;
    float* phase2_targets = nullptr;
    float* final_targets = nullptr;
    unsigned char* transition_layers = nullptr;
    unsigned char* crash_candidates = nullptr;
};

CudaSimulationBackend::CudaSimulationBackend(
    const SimulationConfig& config, NeighborSearch neighbor_search)
    : impl_(std::make_unique<Impl>(config, neighbor_search)) {}

CudaSimulationBackend::~CudaSimulationBackend() = default;

void CudaSimulationBackend::reset(const SwarmState& initial_state) {
    impl_->reset(initial_state);
}

void CudaSimulationBackend::step(const SimulationStepInput& input) {
    impl_->upload_speed_limits(input.speed_limits);
    impl_->compute_control();
    impl_->run_physics(input.physics_dt, input.physics_substeps);
}

CompletionResult CudaSimulationBackend::completion(
    std::span<const std::size_t> indices, const CompletionGate& gate,
    bool transition_active) const {
    return completion_reached(
        impl_->host_initial_state, indices, gate, transition_active);
}

const SwarmState* CudaSimulationBackend::host_state() const noexcept {
    return nullptr;
}

SwarmState* CudaSimulationBackend::mutable_host_state() noexcept {
    return nullptr;
}

SwarmState CudaSimulationBackend::synchronized_state() const {
    return impl_->download_state();
}

std::optional<DeviceSwarmView> CudaSimulationBackend::device_state()
    const noexcept {
    return DeviceSwarmView{
        impl_->positions, impl_->velocities, impl_->config.num_drones};
}

void CudaSimulationBackend::set_speed_limits_for_test(
    std::span<const float> speed_limits) {
    impl_->upload_speed_limits(speed_limits);
}

void CudaSimulationBackend::compute_control_for_test() {
    impl_->compute_control();
}

void CudaSimulationBackend::set_velocity_commands_for_test(
    const VelocityCommands& commands) {
    if (commands.x.size() != impl_->config.num_drones ||
        commands.y.size() != impl_->config.num_drones ||
        commands.z.size() != impl_->config.num_drones) {
        throw std::invalid_argument(
            "CUDA simulation velocity-command count mismatch");
    }
    const auto packed = pack_xyz(commands.x, commands.y, commands.z);
    upload_device(
        impl_->velocity_commands, packed.data(), packed.size(),
        "upload simulation velocity commands");
}

void CudaSimulationBackend::run_physics_for_test(
    float dt, std::size_t substeps) {
    impl_->run_physics(dt, substeps);
}

SwarmState CudaSimulationBackend::download_state_for_test() const {
    return impl_->download_state();
}

std::vector<float>
CudaSimulationBackend::download_velocity_commands_for_test() const {
    std::vector<float> result(impl_->config.num_drones * 3U);
    if (!result.empty()) {
        check_cuda(cudaMemcpy(
            result.data(), impl_->velocity_commands,
            result.size() * sizeof(float), cudaMemcpyDeviceToHost),
            "download simulation velocity commands");
    }
    return result;
}

CudaSimulationDiagnostics
CudaSimulationBackend::diagnostics_for_test() const noexcept {
    return impl_->diagnostics;
}

std::unique_ptr<CudaSimulationBackend> make_cuda_simulation_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search) {
    return std::make_unique<CudaSimulationBackend>(config, neighbor_search);
}

}  // namespace drone
