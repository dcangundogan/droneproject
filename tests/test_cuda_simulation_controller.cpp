#include "cuda/simulation_backend_cuda.hpp"
#include "cuda/simulation_grid.hpp"
#include "sim/controller.hpp"
#include "sim/physics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

drone::SwarmState make_state(std::size_t count) {
    drone::SimulationConfig config;
    config.num_drones = count;
    drone::PhysicsEngine physics(config);
    physics.reset(count);
    auto state = physics.state();
    for (std::size_t i = 0; i < count; ++i) {
        state.z[i] = 5.0F;
        state.target_x[i] = state.x[i];
        state.target_y[i] = state.y[i];
        state.target_z[i] = state.z[i];
        state.armed[i] = 1U;
    }
    return state;
}

void compare_commands(
    const drone::SwarmState& state,
    std::span<const float> speed_limits = {}) {
    drone::SimulationConfig config;
    config.num_drones = state.size();
    drone::ControllerCpu cpu(config, drone::NeighborSearch::all_pairs);
    drone::VelocityCommands expected;
    expected.resize(state.size());
    cpu.compute(state, expected, 0.02F, speed_limits);

    auto cuda = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::all_pairs);
    cuda->reset(state);
    cuda->set_speed_limits_for_test(speed_limits);
    cuda->compute_control_for_test();
    const auto actual = cuda->download_velocity_commands_for_test();
    REQUIRE(actual.size() == state.size() * 3U);
    for (std::size_t i = 0; i < state.size(); ++i) {
        INFO("drone " << i);
        REQUIRE(std::abs(actual[i * 3U] - expected.x[i]) <= 1.0e-6F);
        REQUIRE(std::abs(actual[i * 3U + 1U] - expected.y[i]) <= 1.0e-6F);
        REQUIRE(std::abs(actual[i * 3U + 2U] - expected.z[i]) <= 1.0e-6F);
    }
}

std::uint32_t expected_bucket(
    float x, float y, float z, float cell_size, std::size_t bucket_count) {
    const auto coordinate = [cell_size](float value) {
        return static_cast<int>(std::floor(value / cell_size));
    };
    const auto ux = static_cast<std::uint32_t>(coordinate(x));
    const auto uy = static_cast<std::uint32_t>(coordinate(y));
    const auto uz = static_cast<std::uint32_t>(coordinate(z));
    return (ux * 73856093U ^ uy * 19349663U ^ uz * 83492791U) &
        static_cast<std::uint32_t>(bucket_count - 1U);
}

class DevicePositions {
public:
    explicit DevicePositions(std::span<const float> values) {
        if (cudaMalloc(reinterpret_cast<void**>(&data_),
                       values.size_bytes()) != cudaSuccess) {
            throw std::runtime_error("cudaMalloc positions failed");
        }
        if (cudaMemcpy(data_, values.data(), values.size_bytes(),
                       cudaMemcpyHostToDevice) != cudaSuccess) {
            cudaFree(data_);
            data_ = nullptr;
            throw std::runtime_error("cudaMemcpy positions failed");
        }
    }
    ~DevicePositions() { cudaFree(data_); }
    DevicePositions(const DevicePositions&) = delete;
    DevicePositions& operator=(const DevicePositions&) = delete;
    [[nodiscard]] const float* get() const noexcept { return data_; }

private:
    float* data_ = nullptr;
};

}  // namespace

TEST_CASE("P3 controller ports isolated CPU terms in expression order",
          "[p3][cuda][controller]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");

    SECTION("attraction only") {
        auto state = make_state(1);
        state.target_x[0] = 4.0F;
        state.target_y[0] = -3.0F;
        state.target_z[0] = 7.0F;
        compare_commands(state);
    }
    SECTION("perpendicular damping") {
        auto state = make_state(1);
        state.target_x[0] = 10.0F;
        state.vy[0] = 2.0F;
        compare_commands(state);
    }
    SECTION("pair repulsion") {
        auto state = make_state(2);
        state.x[0] = 0.0F;
        state.x[1] = 2.0F;
        compare_commands(state);
    }
    SECTION("closing-rate boost") {
        auto state = make_state(2);
        state.x[0] = 0.0F;
        state.x[1] = 2.0F;
        state.vx[0] = 1.0F;
        state.vx[1] = -1.0F;
        compare_commands(state);
    }
    SECTION("per-drone speed clamp") {
        auto state = make_state(1);
        state.target_x[0] = 100.0F;
        const std::array limits{1.25F};
        compare_commands(state, limits);
    }
    SECTION("deadband") {
        auto state = make_state(1);
        state.target_x[0] = state.x[0] + 0.1F;
        compare_commands(state);
    }
}

TEST_CASE("P3 grid sorts colliding buckets by bucket then drone index",
          "[p3][cuda][grid]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    constexpr float cell_size = 6.0F;
    const std::vector<float> positions{
        0.0F, 0.0F, 0.0F,
        384.0F, 0.0F, 0.0F,
        -6.0F, 12.0F, 0.0F,
        18.0F, -24.0F, 6.0F,
        0.0F, 0.0F, 0.0F,
        384.0F, 0.0F, 0.0F,
        -6.0F, 12.0F, 0.0F,
        18.0F, -24.0F, 6.0F,
    };
    DevicePositions device(positions);
    drone::cuda::SimulationGrid grid(positions.size() / 3U, cell_size);

    std::vector<drone::cuda::GridEntry> expected;
    for (std::size_t i = 0; i < positions.size() / 3U; ++i) {
        expected.push_back({
            expected_bucket(
                positions[i * 3U], positions[i * 3U + 1U],
                positions[i * 3U + 2U], cell_size, grid.bucket_count()),
            static_cast<std::uint32_t>(i)});
    }
    std::sort(expected.begin(), expected.end(), [](const auto& left, const auto& right) {
        return std::pair{left.bucket, left.index} <
            std::pair{right.bucket, right.index};
    });

    auto state = make_state(positions.size() / 3U);
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.x[i] = positions[i * 3U];
        state.y[i] = positions[i * 3U + 1U];
        state.z[i] = positions[i * 3U + 2U];
    }
    drone::SpatialGridCpu cpu_grid(state.size(), cell_size);
    cpu_grid.build_serial(state);
    for (std::size_t i = 0; i < state.size(); ++i) {
        std::vector<std::size_t> cpu_candidates;
        cpu_grid.for_each_candidate(state, i, [&](std::size_t candidate) {
            cpu_candidates.push_back(candidate);
        });

        std::vector<std::size_t> gpu_candidates;
        std::vector<std::uint32_t> visited;
        const int cell_x = static_cast<int>(std::floor(state.x[i] / cell_size));
        const int cell_y = static_cast<int>(std::floor(state.y[i] / cell_size));
        const int cell_z = static_cast<int>(std::floor(state.z[i] / cell_size));
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const std::uint32_t bucket = expected_bucket(
                        static_cast<float>(cell_x + dx) * cell_size,
                        static_cast<float>(cell_y + dy) * cell_size,
                        static_cast<float>(cell_z + dz) * cell_size,
                        cell_size, grid.bucket_count());
                    if (std::find(visited.begin(), visited.end(), bucket) !=
                        visited.end()) {
                        continue;
                    }
                    visited.push_back(bucket);
                    for (const auto& entry : expected) {
                        if (entry.bucket == bucket) {
                            gpu_candidates.push_back(entry.index);
                        }
                    }
                }
            }
        }
        REQUIRE(gpu_candidates == cpu_candidates);
    }

    for (int repeat = 0; repeat < 20; ++repeat) {
        grid.build(device.get());
        REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
        REQUIRE(grid.download_entries_for_test() == expected);
    }
}

TEST_CASE("P3 CUDA backend records one controller and five physics launches",
          "[p3][cuda][controller][cadence]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::SimulationConfig config;
    config.num_drones = 2;
    auto backend = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::spatial_grid);
    const auto state = make_state(2);
    backend->reset(state);
    backend->step({{}, {}, 0.02F, 0.004F, 5U});
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
    const auto diagnostics = backend->diagnostics_for_test();
    REQUIRE(diagnostics.control_launches == 1U);
    REQUIRE(diagnostics.physics_launches == 5U);
}
