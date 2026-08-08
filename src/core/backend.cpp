#include "core/backend.hpp"

#include "cpu/backend_cpu.hpp"
#ifdef DRONE_HAS_CUDA
#include "cuda/backend_cuda.hpp"
#endif

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace drone {
namespace {

std::optional<BackendKind> parse_backend_override(const char* value) {
    if (value == nullptr) return std::nullopt;
    std::string normalized(value);
    const auto non_space = [](unsigned char character) {
        return std::isspace(character) == 0;
    };
    normalized.erase(
        normalized.begin(),
        std::find_if(normalized.begin(), normalized.end(), non_space)
    );
    normalized.erase(
        std::find_if(normalized.rbegin(), normalized.rend(), non_space).base(),
        normalized.end()
    );
    std::transform(
        normalized.begin(), normalized.end(), normalized.begin(),
        [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        }
    );
    if (normalized == "cpu_par") return BackendKind::cpu_parallel;
    if (normalized == "gpu") return BackendKind::cuda;
    return std::nullopt;
}

}  // namespace

std::optional<DroneTelemetry> ISwarmBackend::read_drone(
    std::size_t index) const noexcept {
    const SwarmState& state = read_state();
    if (index >= state.size()) return std::nullopt;
    return DroneTelemetry{
        state.x[index], state.y[index], state.z[index],
        state.vx[index], state.vy[index], state.vz[index], state.yaw[index],
        state.battery[index], state.health[index], state.armed[index] != 0,
        state.crashed[index] != 0};
}

BackendKind pick_backend(std::size_t count, bool cuda_available) {
#ifdef _WIN32
    char* environment_value = nullptr;
    std::size_t environment_length = 0;
    if (_dupenv_s(
            &environment_value, &environment_length, "DRONE_BACKEND"
        ) == 0 && environment_value != nullptr) {
        const auto forced = parse_backend_override(environment_value);
        std::free(environment_value);
        if (forced.has_value()) return *forced;
    }
#else
    if (const char* environment_value = std::getenv("DRONE_BACKEND")) {
        if (const auto forced = parse_backend_override(environment_value)) {
            return *forced;
        }
    }
#endif
    return cuda_available && count >= gpu_crossover_n
        ? BackendKind::cuda
        : BackendKind::cpu_parallel;
}

std::string_view backend_name(BackendKind backend) noexcept {
    return backend == BackendKind::cuda ? "gpu" : "cpu_par";
}

#ifndef DRONE_HAS_CUDA
bool cuda_runtime_available() noexcept { return false; }
#endif

std::unique_ptr<ISwarmBackend> make_backend(
    BackendKind backend, const SimulationConfig& config,
    NeighborSearch neighbor_search
) {
    if (backend == BackendKind::cuda) {
#ifdef DRONE_HAS_CUDA
        return make_cuda_backend(config, neighbor_search);
#else
        throw std::runtime_error(
            "CUDA backend requested, but this build has DRONE_ENABLE_CUDA=OFF"
        );
#endif
    }
    return make_cpu_backend(config, neighbor_search);
}

std::unique_ptr<ISwarmBackend> make_backend(
    const SimulationConfig& config, NeighborSearch neighbor_search
) {
    return make_backend(
        pick_backend(config.num_drones, cuda_runtime_available()), config,
        neighbor_search
    );
}

}  // namespace drone
