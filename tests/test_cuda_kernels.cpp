#include "cuda/kernels.hpp"
#include "core/backend.hpp"
#include "core/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

class DeviceBuffer {
public:
    explicit DeviceBuffer(std::size_t count) {
        if (cudaMalloc(
                reinterpret_cast<void**>(&data_), count * sizeof(float)
            ) != cudaSuccess) {
            throw std::runtime_error("cudaMalloc failed");
        }
    }
    ~DeviceBuffer() { cudaFree(data_); }
    DeviceBuffer(const DeviceBuffer&) = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
    [[nodiscard]] float* get() noexcept { return data_; }
    [[nodiscard]] const float* get() const noexcept { return data_; }

private:
    float* data_ = nullptr;
};

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

TEST_CASE("CUDA backend exposes device state and bounded telemetry", "[cuda][r3]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::SimulationConfig config;
    config.num_drones = 25;
    auto backend = drone::make_backend(drone::BackendKind::cuda, config);
    const auto device = backend->device_state();
    REQUIRE(device.has_value());
    REQUIRE(device->positions_xyz != nullptr);
    REQUIRE(device->velocities_xyz != nullptr);
    REQUIRE(device->count == 25);
    REQUIRE(backend->read_drone(0).has_value());
    REQUIRE_FALSE(backend->read_drone(25).has_value());
}

std::vector<float> make_positions(std::size_t count) {
    std::vector<float> result(count * 3U);
    for (std::size_t i = 0; i < count; ++i) {
        result[i * 3U + 0U] = static_cast<float>(i % 19U) * 0.71F;
        result[i * 3U + 1U] = static_cast<float>((i / 19U) % 17U) * 0.83F;
        result[i * 3U + 2U] = 2.0F + static_cast<float>(i % 7U) * 0.37F;
    }
    return result;
}

std::vector<float> make_velocities(std::size_t count) {
    std::vector<float> result(count * 3U);
    for (std::size_t i = 0; i < count; ++i) {
        result[i * 3U + 0U] = static_cast<float>(static_cast<int>(i % 11U) - 5) * 0.13F;
        result[i * 3U + 1U] = static_cast<float>(static_cast<int>(i % 13U) - 6) * -0.09F;
        result[i * 3U + 2U] = static_cast<float>(static_cast<int>(i % 5U) - 2) * 0.07F;
    }
    return result;
}

std::vector<float> cpu_apf(
    const std::vector<float>& positions,
    const std::vector<float>& velocities,
    const drone::cuda::ApfParameters& parameters
) {
    const std::size_t count = positions.size() / 3U;
    std::vector<float> output(positions.size(), 0.0F);
    for (std::size_t i = 0; i < count; ++i) {
        float result_x = 0.0F;
        float result_y = 0.0F;
        float result_z = 0.0F;
        for (std::size_t j = 0; j < count; ++j) {
            if (i == j) continue;
            const float dx = positions[i * 3U] - positions[j * 3U];
            const float dy = positions[i * 3U + 1U] - positions[j * 3U + 1U];
            const float dz = positions[i * 3U + 2U] - positions[j * 3U + 2U];
            const float distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (distance >= parameters.avoidance_radius) continue;
            const float safe = std::max(distance, parameters.safe_distance_floor);
            const float inverse = 1.0F / safe;
            float magnitude = parameters.repulsion_gain *
                (inverse - 1.0F / parameters.avoidance_radius) * inverse * inverse;
            const float radial_x = dx / safe;
            const float radial_y = dy / safe;
            const float radial_z = dz / safe;
            float closing =
                (velocities[j * 3U] - velocities[i * 3U]) * radial_x +
                (velocities[j * 3U + 1U] - velocities[i * 3U + 1U]) * radial_y +
                (velocities[j * 3U + 2U] - velocities[i * 3U + 2U]) * radial_z;
            closing = std::max(closing, 0.0F);
            magnitude *= 1.0F + parameters.approach_boost *
                std::min(closing / parameters.maximum_velocity, 1.0F);
            result_x += radial_x * magnitude;
            result_y += radial_y * magnitude;
            result_z += radial_z * magnitude;
        }
        output[i * 3U] = result_x;
        output[i * 3U + 1U] = result_y;
        output[i * 3U + 2U] = result_z;
    }
    return output;
}

void check_apf(std::size_t count) {
    const auto positions = make_positions(count);
    const auto velocities = make_velocities(count);
    const drone::cuda::ApfParameters parameters{};
    const auto expected = cpu_apf(positions, velocities, parameters);
    DeviceBuffer device_positions(positions.size());
    DeviceBuffer device_velocities(velocities.size());
    DeviceBuffer device_output(expected.size());
    REQUIRE(cudaMemcpy(
        device_positions.get(), positions.data(), positions.size() * sizeof(float),
        cudaMemcpyHostToDevice
    ) == cudaSuccess);
    REQUIRE(cudaMemcpy(
        device_velocities.get(), velocities.data(), velocities.size() * sizeof(float),
        cudaMemcpyHostToDevice
    ) == cudaSuccess);
    drone::cuda::launch_apf_repulsion(
        device_positions.get(), device_velocities.get(), device_output.get(),
        count, parameters
    );
    REQUIRE(cudaGetLastError() == cudaSuccess);
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
    std::vector<float> actual(expected.size());
    REQUIRE(cudaMemcpy(
        actual.data(), device_output.get(), actual.size() * sizeof(float),
        cudaMemcpyDeviceToHost
    ) == cudaSuccess);
    for (std::size_t i = 0; i < actual.size(); ++i) {
        REQUIRE(std::abs(actual[i] - expected[i]) <= 2.0e-4F);
    }
}

}  // namespace

TEST_CASE("CUDA APF kernel matches CPU ordering", "[cuda][parity][phase4]") {
    if (!cuda_available()) {
        SKIP("CUDA runtime/device unavailable");
    }
    SECTION("N=100") { check_apf(100); }
    SECTION("N=1000") { check_apf(1000); }
}

TEST_CASE("CUDA commit kernel updates velocity and position", "[cuda][phase4]") {
    if (!cuda_available()) {
        SKIP("CUDA runtime/device unavailable");
    }
    constexpr std::size_t count = 100;
    auto positions = make_positions(count);
    auto velocities = make_velocities(count);
    const auto new_velocities = make_velocities(count);
    const auto initial_positions = positions;
    DeviceBuffer device_positions(positions.size());
    DeviceBuffer device_velocities(velocities.size());
    DeviceBuffer device_new_velocities(new_velocities.size());
    REQUIRE(cudaMemcpy(device_positions.get(), positions.data(), positions.size() * sizeof(float), cudaMemcpyHostToDevice) == cudaSuccess);
    REQUIRE(cudaMemcpy(device_velocities.get(), velocities.data(), velocities.size() * sizeof(float), cudaMemcpyHostToDevice) == cudaSuccess);
    REQUIRE(cudaMemcpy(device_new_velocities.get(), new_velocities.data(), new_velocities.size() * sizeof(float), cudaMemcpyHostToDevice) == cudaSuccess);
    drone::cuda::launch_commit_and_integrate(
        device_positions.get(), device_velocities.get(), device_new_velocities.get(),
        count, 0.02F
    );
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
    REQUIRE(cudaMemcpy(positions.data(), device_positions.get(), positions.size() * sizeof(float), cudaMemcpyDeviceToHost) == cudaSuccess);
    REQUIRE(cudaMemcpy(velocities.data(), device_velocities.get(), velocities.size() * sizeof(float), cudaMemcpyDeviceToHost) == cudaSuccess);
    for (std::size_t i = 0; i < velocities.size(); ++i) {
        REQUIRE(velocities[i] == new_velocities[i]);
        REQUIRE(std::abs(
            positions[i] - (initial_positions[i] + 0.02F * new_velocities[i])
        ) <= 1.0e-6F);
    }
}

TEST_CASE("CPU and CUDA backends agree over multiple steps", "[cuda][backend][parity][phase4]") {
    if (!cuda_available()) {
        SKIP("CUDA runtime/device unavailable");
    }
    const auto check_count = [](std::size_t count) {
        drone::SimulationConfig config;
        config.num_drones = count;
        auto cpu = drone::make_backend(drone::BackendKind::cpu_parallel, config);
        auto gpu = drone::make_backend(drone::BackendKind::cuda, config);
        for (std::size_t step = 0; step < 50U; ++step) {
            cpu->build_neighbors();
            gpu->build_neighbors();
            cpu->compute_control(0.02F);
            gpu->compute_control(0.02F);
            cpu->integrate(0.02F);
            gpu->integrate(0.02F);
        }
        const auto& cpu_state = cpu->read_state();
        const auto& gpu_state = gpu->read_state();
        double squared_error = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double dx = static_cast<double>(cpu_state.x[i]) - gpu_state.x[i];
            const double dy = static_cast<double>(cpu_state.y[i]) - gpu_state.y[i];
            const double dz = static_cast<double>(cpu_state.z[i]) - gpu_state.z[i];
            squared_error += dx * dx + dy * dy + dz * dz;
        }
        const double rms = std::sqrt(squared_error / static_cast<double>(count));
        INFO("N=" << count << " position RMS error: " << rms << " m");
        REQUIRE(rms <= 0.1);
    };
    SECTION("N=100") { check_count(100); }
    SECTION("N=1000") { check_count(1000); }
}

TEST_CASE(
    "CUDA spatial grid agrees with CUDA all-pairs",
    "[cuda][grid][parity][phase5]"
) {
    if (!cuda_available()) {
        SKIP("CUDA runtime/device unavailable");
    }
    const auto check_count = [](std::size_t count) {
        drone::SimulationConfig config;
        config.num_drones = count;
        auto all_pairs = drone::make_backend(
            drone::BackendKind::cuda, config,
            drone::NeighborSearch::all_pairs
        );
        auto grid = drone::make_backend(
            drone::BackendKind::cuda, config,
            drone::NeighborSearch::spatial_grid
        );
        for (std::size_t step = 0; step < 20U; ++step) {
            all_pairs->build_neighbors();
            grid->build_neighbors();
            all_pairs->compute_control(0.02F);
            grid->compute_control(0.02F);
            all_pairs->integrate(0.02F);
            grid->integrate(0.02F);
        }
        const auto& expected = all_pairs->read_state();
        const auto& actual = grid->read_state();
        double squared_error = 0.0;
        bool discrete_state_equal = true;
        for (std::size_t i = 0; i < count; ++i) {
            const double dx = static_cast<double>(expected.x[i]) - actual.x[i];
            const double dy = static_cast<double>(expected.y[i]) - actual.y[i];
            const double dz = static_cast<double>(expected.z[i]) - actual.z[i];
            squared_error += dx * dx + dy * dy + dz * dz;
            discrete_state_equal = discrete_state_equal &&
                expected.armed[i] == actual.armed[i] &&
                expected.crashed[i] == actual.crashed[i];
        }
        REQUIRE(discrete_state_equal);
        const double rms = std::sqrt(squared_error / static_cast<double>(count));
        INFO("N=" << count << " grid/all-pairs position RMS: " << rms);
        REQUIRE(rms <= 0.1);
    };

    SECTION("N=100") { check_count(100U); }
    SECTION("N=1000") { check_count(1000U); }
}
