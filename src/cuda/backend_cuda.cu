#include "cuda/backend_cuda.hpp"

#include "core/benchmark_workload.hpp"
#include "cuda/kernels.hpp"
#include "cuda/spatial_grid_cuda.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <cuda_runtime_api.h>

namespace drone {
namespace {

void check_cuda(cudaError_t result, const char* operation) {
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string(operation) + ": " + cudaGetErrorString(result)
        );
    }
}

class CudaSwarmBackend final : public ISwarmBackend {
public:
    explicit CudaSwarmBackend(
        const SimulationConfig& config, NeighborSearch neighbor_search
    ) : config_(config), neighbor_search_(neighbor_search) {
        reset(config.num_drones);
    }

    ~CudaSwarmBackend() override {
        if (telemetry_readback_pending_ && telemetry_readback_event_ != nullptr) {
            cudaEventSynchronize(telemetry_readback_event_);
        }
        cudaFree(device_positions_);
        cudaFree(device_velocities_);
        cudaFree(device_new_velocities_);
        cudaFreeHost(host_read_positions_);
        cudaFreeHost(host_read_velocities_);
        if (telemetry_readback_event_ != nullptr) {
            cudaEventDestroy(telemetry_readback_event_);
        }
        release_grid();
    }

    void reset(std::size_t count) override {
        if (telemetry_readback_pending_ && telemetry_readback_event_ != nullptr) {
            cudaEventSynchronize(telemetry_readback_event_);
        }
        cudaFree(device_positions_);
        cudaFree(device_velocities_);
        cudaFree(device_new_velocities_);
        device_positions_ = nullptr;
        device_velocities_ = nullptr;
        device_new_velocities_ = nullptr;
        cudaFreeHost(host_read_positions_);
        cudaFreeHost(host_read_velocities_);
        host_read_positions_ = nullptr;
        host_read_velocities_ = nullptr;
        if (telemetry_readback_event_ != nullptr) {
            cudaEventDestroy(telemetry_readback_event_);
        }
        telemetry_readback_event_ = nullptr;
        telemetry_readback_pending_ = false;
        error_message_[0] = '\0';
        healthy_.store(true, std::memory_order_release);
        release_grid();
        if (count > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            throw std::length_error("CUDA backend supports at most INT_MAX drones");
        }
        config_.num_drones = count;
        host_state_ = SwarmState{};
        host_state_.resize(count);
        host_aos_.assign(count * 3U, 0.0F);
        initialize_benchmark_workload(host_state_, config_.benchmark_seed);
        const std::size_t bytes = host_aos_.size() * sizeof(float);
        if (bytes != 0U) {
            check_cuda(cudaMallocHost(
                reinterpret_cast<void**>(&host_read_positions_), bytes),
                "cudaMallocHost telemetry positions");
            check_cuda(cudaMallocHost(
                reinterpret_cast<void**>(&host_read_velocities_), bytes),
                "cudaMallocHost telemetry velocities");
            check_cuda(cudaEventCreateWithFlags(
                &telemetry_readback_event_, cudaEventDisableTiming),
                "cudaEventCreate telemetry readback");
        }
        check_cuda(cudaMalloc(
            reinterpret_cast<void**>(&device_positions_), bytes
        ), "cudaMalloc positions");
        check_cuda(cudaMalloc(
            reinterpret_cast<void**>(&device_velocities_), bytes
        ), "cudaMalloc velocities");
        check_cuda(cudaMalloc(
            reinterpret_cast<void**>(&device_new_velocities_), bytes
        ), "cudaMalloc new velocities");
        pack_positions();
        check_cuda(cudaMemcpy(
            device_positions_, host_aos_.data(), bytes, cudaMemcpyHostToDevice
        ), "upload positions");
        pack_velocities();
        check_cuda(cudaMemcpy(
            device_velocities_, host_aos_.data(), bytes, cudaMemcpyHostToDevice
        ), "upload velocities");

        cell_size_ = std::max(
            config_.avoidance_radius, config_.collision_radius * 2.0F
        );
        if (neighbor_search_ == NeighborSearch::spatial_grid && count > 0U) {
            bucket_count_ = std::bit_ceil(std::max<std::size_t>(64U, count * 2U));
            check_cuda(cudaMalloc(
                reinterpret_cast<void**>(&device_particle_buckets_),
                count * sizeof(std::uint32_t)
            ), "cudaMalloc particle buckets");
            check_cuda(cudaMalloc(
                reinterpret_cast<void**>(&device_cell_counts_),
                bucket_count_ * sizeof(std::uint32_t)
            ), "cudaMalloc cell counts");
            check_cuda(cudaMalloc(
                reinterpret_cast<void**>(&device_cell_offsets_),
                (bucket_count_ + 1U) * sizeof(std::uint32_t)
            ), "cudaMalloc cell offsets");
            check_cuda(cudaMalloc(
                reinterpret_cast<void**>(&device_cell_cursors_),
                bucket_count_ * sizeof(std::uint32_t)
            ), "cudaMalloc cell cursors");
            check_cuda(cudaMalloc(
                reinterpret_cast<void**>(&device_sorted_indices_),
                count * sizeof(std::uint32_t)
            ), "cudaMalloc sorted indices");
            scan_temp_bytes_ = cuda::spatial_grid_scan_temp_bytes(
                device_cell_counts_, device_cell_offsets_, bucket_count_
            );
            if (scan_temp_bytes_ > 0U) {
                check_cuda(cudaMalloc(
                    &device_scan_temp_, scan_temp_bytes_
                ), "cudaMalloc CUB scan storage");
            }
        }
        neighbors_built_ = false;
    }

    void build_neighbors() override {
        if (neighbor_search_ == NeighborSearch::all_pairs ||
            config_.num_drones == 0U) return;
        cuda::launch_build_spatial_grid(
            device_positions_, config_.num_drones, cell_size_, bucket_count_,
            device_particle_buckets_, device_cell_counts_, device_cell_offsets_,
            device_cell_cursors_, device_sorted_indices_, device_scan_temp_,
            scan_temp_bytes_
        );
        check_cuda(cudaGetLastError(), "build CUDA spatial grid");
        neighbors_built_ = true;
    }

    void compute_control(float dt) override {
        if (neighbor_search_ == NeighborSearch::spatial_grid &&
            !neighbors_built_) {
            build_neighbors();
        }
        cuda::SwarmStepParameters parameters;
        parameters.separation_radius = config_.collision_radius;
        parameters.cohesion_radius = config_.avoidance_radius;
        parameters.alignment_radius = config_.avoidance_radius;
        parameters.separation_weight = 1.0F;
        parameters.cohesion_weight = 0.05F;
        parameters.alignment_weight = 0.05F;
        parameters.target_weight = 0.1F;
        parameters.dt = dt;
        parameters.maximum_velocity = config_.max_velocity_xy;
        if (neighbor_search_ == NeighborSearch::spatial_grid) {
            cuda::launch_swarm_step_grid(
                device_positions_, device_velocities_, device_new_velocities_,
                config_.num_drones, cell_size_, bucket_count_,
                device_cell_counts_, device_cell_offsets_,
                device_sorted_indices_, parameters
            );
            check_cuda(cudaGetLastError(), "launch grid swarm_step");
        } else {
            cuda::launch_swarm_step(
                device_positions_, device_velocities_, device_new_velocities_,
                config_.num_drones, parameters
            );
            check_cuda(cudaGetLastError(), "launch swarm_step");
        }
    }

    void integrate(float dt) override {
        cuda::launch_commit_and_integrate(
            device_positions_, device_velocities_, device_new_velocities_,
            config_.num_drones, dt
        );
        check_cuda(cudaGetLastError(), "launch commit_and_integrate");
        neighbors_built_ = false;
    }

    [[nodiscard]] const SwarmState& read_state() const noexcept override {
        begin_state_readback();
        if (!telemetry_readback_pending_) return host_state_;
        const cudaError_t status = cudaEventSynchronize(telemetry_readback_event_);
        if (status != cudaSuccess) {
            set_error("cudaEventSynchronize telemetry readback", status);
            telemetry_readback_pending_ = false;
            return host_state_;
        }
        unpack_state_readback();
        telemetry_readback_pending_ = false;
        return host_state_;
    }

    void begin_state_readback() const noexcept override {
        if (telemetry_readback_pending_) return;
        const std::size_t bytes = host_aos_.size() * sizeof(float);
        if (bytes == 0U || telemetry_readback_event_ == nullptr) return;
        cudaError_t status = cudaMemcpyAsync(
            host_read_positions_, device_positions_, bytes,
            cudaMemcpyDeviceToHost, nullptr);
        if (status != cudaSuccess) {
            set_error("cudaMemcpyAsync telemetry positions", status);
            telemetry_readback_pending_ = false;
            return;
        }
        status = cudaMemcpyAsync(
            host_read_velocities_, device_velocities_, bytes,
            cudaMemcpyDeviceToHost, nullptr);
        if (status != cudaSuccess) {
            set_error("cudaMemcpyAsync telemetry velocities", status);
            telemetry_readback_pending_ = false;
            return;
        }
        status = cudaEventRecord(telemetry_readback_event_, nullptr);
        if (status != cudaSuccess) {
            set_error("cudaEventRecord telemetry readback", status);
            telemetry_readback_pending_ = false;
            return;
        }
        telemetry_readback_pending_ = true;
    }

    [[nodiscard]] bool state_readback_ready() const noexcept override {
        if (!telemetry_readback_pending_) return true;
        const cudaError_t status = cudaEventQuery(telemetry_readback_event_);
        if (status == cudaSuccess) return true;
        if (status == cudaErrorNotReady) return false;
        set_error("cudaEventQuery telemetry readback", status);
        telemetry_readback_pending_ = false;
        return true;
    }

    [[nodiscard]] const SwarmState& finish_state_readback() const noexcept override {
        if (!state_readback_ready()) return host_state_;
        if (telemetry_readback_pending_) unpack_state_readback();
        telemetry_readback_pending_ = false;
        return host_state_;
    }

    [[nodiscard]] bool healthy() const noexcept override {
        return healthy_.load(std::memory_order_acquire);
    }

    [[nodiscard]] std::string_view error() const noexcept override {
        if (healthy()) return {};
        return error_message_.data();
    }

private:
    void unpack_state_readback() const noexcept {
        for (std::size_t i = 0; i < config_.num_drones; ++i) {
            host_state_.x[i] = host_read_positions_[i * 3U];
            host_state_.y[i] = host_read_positions_[i * 3U + 1U];
            host_state_.z[i] = host_read_positions_[i * 3U + 2U];
            host_state_.vx[i] = host_read_velocities_[i * 3U];
            host_state_.vy[i] = host_read_velocities_[i * 3U + 1U];
            host_state_.vz[i] = host_read_velocities_[i * 3U + 2U];
        }
    }

public:

    [[nodiscard]] std::optional<DeviceSwarmView> device_state() const noexcept override {
        return DeviceSwarmView{
            device_positions_, device_velocities_, config_.num_drones};
    }

    [[nodiscard]] std::optional<DroneTelemetry> read_drone(
        std::size_t index) const noexcept override {
        if (index >= config_.num_drones) return std::nullopt;
        float position[3]{};
        float velocity[3]{};
        const cudaError_t position_status = cudaMemcpy(
            position, device_positions_ + index * 3U,
            sizeof(position), cudaMemcpyDeviceToHost);
        if (position_status != cudaSuccess) {
            set_error("cudaMemcpy drone position", position_status);
            return std::nullopt;
        }
        const cudaError_t velocity_status = cudaMemcpy(
            velocity, device_velocities_ + index * 3U,
            sizeof(velocity), cudaMemcpyDeviceToHost);
        if (velocity_status != cudaSuccess) {
            set_error("cudaMemcpy drone velocity", velocity_status);
            return std::nullopt;
        }
        return DroneTelemetry{
            position[0], position[1], position[2],
            velocity[0], velocity[1], velocity[2],
            std::atan2(velocity[1], velocity[0]),
            1.0F, 1.0F, true, false};
    }

private:
    void set_error(const char* operation, cudaError_t status) const noexcept {
        if (!healthy_.load(std::memory_order_acquire)) return;
        if (error_setting_.test_and_set(std::memory_order_acquire)) return;
        std::snprintf(
            error_message_.data(), error_message_.size(), "%s: %s",
            operation, cudaGetErrorString(status));
        healthy_.store(false, std::memory_order_release);
        error_setting_.clear(std::memory_order_release);
    }

    void release_grid() noexcept {
        cudaFree(device_particle_buckets_);
        cudaFree(device_cell_counts_);
        cudaFree(device_cell_offsets_);
        cudaFree(device_cell_cursors_);
        cudaFree(device_sorted_indices_);
        cudaFree(device_scan_temp_);
        device_particle_buckets_ = nullptr;
        device_cell_counts_ = nullptr;
        device_cell_offsets_ = nullptr;
        device_cell_cursors_ = nullptr;
        device_sorted_indices_ = nullptr;
        device_scan_temp_ = nullptr;
        scan_temp_bytes_ = 0U;
        bucket_count_ = 0U;
        neighbors_built_ = false;
    }

    void pack_positions() {
        for (std::size_t i = 0; i < config_.num_drones; ++i) {
            host_aos_[i * 3U] = host_state_.x[i];
            host_aos_[i * 3U + 1U] = host_state_.y[i];
            host_aos_[i * 3U + 2U] = host_state_.z[i];
        }
    }

    void pack_velocities() {
        for (std::size_t i = 0; i < config_.num_drones; ++i) {
            host_aos_[i * 3U] = host_state_.vx[i];
            host_aos_[i * 3U + 1U] = host_state_.vy[i];
            host_aos_[i * 3U + 2U] = host_state_.vz[i];
        }
    }

    SimulationConfig config_;
    NeighborSearch neighbor_search_;
    mutable SwarmState host_state_;
    mutable StateBuffer<float> host_aos_;
    mutable float* host_read_positions_ = nullptr;
    mutable float* host_read_velocities_ = nullptr;
    mutable cudaEvent_t telemetry_readback_event_ = nullptr;
    mutable bool telemetry_readback_pending_ = false;
    mutable std::atomic_bool healthy_{true};
    mutable std::atomic_flag error_setting_ = ATOMIC_FLAG_INIT;
    mutable std::array<char, 192> error_message_{};
    float* device_positions_ = nullptr;
    float* device_velocities_ = nullptr;
    float* device_new_velocities_ = nullptr;
    float cell_size_ = 1.0F;
    std::size_t bucket_count_ = 0U;
    std::size_t scan_temp_bytes_ = 0U;
    bool neighbors_built_ = false;
    std::uint32_t* device_particle_buckets_ = nullptr;
    std::uint32_t* device_cell_counts_ = nullptr;
    std::uint32_t* device_cell_offsets_ = nullptr;
    std::uint32_t* device_cell_cursors_ = nullptr;
    std::uint32_t* device_sorted_indices_ = nullptr;
    void* device_scan_temp_ = nullptr;
};

}  // namespace

bool cuda_runtime_available() noexcept {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

std::unique_ptr<ISwarmBackend> make_cuda_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search
) {
    return std::make_unique<CudaSwarmBackend>(config, neighbor_search);
}

}  // namespace drone
