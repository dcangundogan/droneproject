#include "cuda/simulation_backend_cuda.hpp"

#include "cuda/simulation_grid.hpp"
#include "cuda/simulation_kernels.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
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
void allocate_pinned(T*& pointer, std::size_t count, const char* operation) {
    pointer = nullptr;
    if (count == 0U) return;
    check_cuda(cudaHostAlloc(
        reinterpret_cast<void**>(&pointer), count * sizeof(T),
        cudaHostAllocDefault), operation);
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
    std::span<const float> x,
    std::span<const float> y,
    std::span<const float> z) {
    std::vector<float> packed(x.size() * 3U);
    for (std::size_t i = 0; i < x.size(); ++i) {
        packed[i * 3U] = x[i];
        packed[i * 3U + 1U] = y[i];
        packed[i * 3U + 2U] = z[i];
    }
    return packed;
}

std::vector<float> pack_xyz(
    const StateBuffer<float>& x,
    const StateBuffer<float>& y,
    const StateBuffer<float>& z) {
    return pack_xyz(
        std::span<const float>{x.data(), x.size()},
        std::span<const float>{y.data(), y.size()},
        std::span<const float>{z.data(), z.size()});
}

// One complete host staging set for an operational readback, plus the event
// that says when its copies have landed. Two of these let a new copy start
// while the previously completed one is still published.
struct ReadbackStaging {
    float* positions = nullptr;
    float* velocities = nullptr;
    float* targets = nullptr;
    float* motors = nullptr;
    float* roll = nullptr;
    float* pitch = nullptr;
    float* yaw = nullptr;
    float* battery = nullptr;
    float* health = nullptr;
    unsigned char* armed = nullptr;
    unsigned char* crashed = nullptr;
    cudaEvent_t event = nullptr;
    bool in_flight = false;
};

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
        cudaFree(obstacles);
        cudaFree(transition_active);
        cudaFree(device_layer_z);
        cudaFree(device_transition_phase);
        cudaFree(completion_indices);
        cudaFree(completion_flags);
        for (auto& staging : readback) {
            cudaFreeHost(staging.positions);
            cudaFreeHost(staging.velocities);
            cudaFreeHost(staging.targets);
            cudaFreeHost(staging.motors);
            cudaFreeHost(staging.roll);
            cudaFreeHost(staging.pitch);
            cudaFreeHost(staging.yaw);
            cudaFreeHost(staging.battery);
            cudaFreeHost(staging.health);
            cudaFreeHost(staging.armed);
            cudaFreeHost(staging.crashed);
            if (staging.event != nullptr) cudaEventDestroy(staging.event);
            staging = ReadbackStaging{};
        }
        if (readback_stream != nullptr) {
            cudaStreamDestroy(readback_stream);
            readback_stream = nullptr;
        }
        readback_write = 0U;
        published_valid = false;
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
        obstacles = nullptr;
        transition_active = nullptr;
        device_layer_z = nullptr;
        device_transition_phase = nullptr;
        completion_indices = nullptr;
        completion_flags = nullptr;
        obstacle_capacity = 0U;
        obstacle_count = 0U;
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
        allocate_device(
            transition_active, count,
            "cudaMalloc simulation transition active mask");
        allocate_device(device_layer_z, 4U, "cudaMalloc simulation layer altitudes");
        allocate_device(
            device_transition_phase, 1U,
            "cudaMalloc simulation transition phase");
        allocate_device(
            completion_indices, count,
            "cudaMalloc simulation completion indices");
        allocate_device(
            completion_flags, 2U, "cudaMalloc simulation completion flags");
        completion_index_scratch.assign(count, 0U);
        cached_completion_indices.clear();

        // The readback runs on its own stream so an operational copy never
        // serializes behind, or ahead of, the render/compute work.
        check_cuda(
            cudaStreamCreateWithFlags(&readback_stream, cudaStreamNonBlocking),
            "create simulation readback stream");
        for (auto& staging : readback) {
            allocate_pinned(
                staging.positions, count * 3U, "cudaHostAlloc readback positions");
            allocate_pinned(
                staging.velocities, count * 3U, "cudaHostAlloc readback velocities");
            allocate_pinned(
                staging.targets, count * 3U, "cudaHostAlloc readback targets");
            allocate_pinned(
                staging.motors, count * 4U, "cudaHostAlloc readback motors");
            allocate_pinned(staging.roll, count, "cudaHostAlloc readback roll");
            allocate_pinned(staging.pitch, count, "cudaHostAlloc readback pitch");
            allocate_pinned(staging.yaw, count, "cudaHostAlloc readback yaw");
            allocate_pinned(
                staging.battery, count, "cudaHostAlloc readback battery");
            allocate_pinned(staging.health, count, "cudaHostAlloc readback health");
            allocate_pinned(staging.armed, count, "cudaHostAlloc readback armed");
            allocate_pinned(
                staging.crashed, count, "cudaHostAlloc readback crashed");
            check_cuda(
                cudaEventCreateWithFlags(&staging.event, cudaEventDisableTiming),
                "create simulation readback event");
            staging.in_flight = false;
        }
        readback_write = 0U;
        published_valid = false;
        published_snapshot.resize(count);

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
            check_cuda(cudaMemset(
                transition_active, 0, count * sizeof(unsigned char)),
                "clear simulation transition active mask");
        }
        check_cuda(cudaMemset(
            device_layer_z, 0, 4U * sizeof(float)),
            "clear simulation layer altitudes");
        const int no_transition = static_cast<int>(TransitionPhase::none);
        upload_device(
            device_transition_phase, &no_transition, 1U,
            "initialize simulation transition phase");
        host_transition_phase = TransitionPhase::none;
        grid = std::make_unique<cuda::SimulationGrid>(
            count, std::max(
                config.avoidance_radius, config.collision_radius * 2.0F));
        cached_generations = {};
        diagnostics = {};
        diagnostics.target_uploads = 1U;
        diagnostics.speed_uploads = 1U;
        diagnostics.transition_uploads = 1U;
        diagnostics.obstacle_uploads = 1U;
        diagnostics.uploaded_bytes = count * (
            3U * sizeof(float) + sizeof(unsigned char) + sizeof(float) +
            6U * sizeof(float) + sizeof(unsigned char));
    }

    void apply_control_updates(const ControlUpdate& update) {
        if (update.state == nullptr ||
            update.state->size() != config.num_drones) {
            throw std::invalid_argument("CUDA control-update state mismatch");
        }
        const std::size_t count = config.num_drones;
        if (update.generations.target != cached_generations.target) {
            const auto packed_targets = pack_xyz(
                update.state->target_x, update.state->target_y,
                update.state->target_z);
            upload_device(
                targets, packed_targets.data(), packed_targets.size(),
                "upload changed simulation targets");
            upload_device(
                armed, update.state->armed.data(), count,
                "upload changed simulation armed state");
            cached_generations.target = update.generations.target;
            ++diagnostics.target_uploads;
            diagnostics.uploaded_bytes +=
                packed_targets.size() * sizeof(float) +
                count * sizeof(unsigned char);
        }
        if (update.generations.speed != cached_generations.speed) {
            upload_speed_limits(update.speed_limits);
            cached_generations.speed = update.generations.speed;
            ++diagnostics.speed_uploads;
            diagnostics.uploaded_bytes += count * sizeof(float);
        }
        if (update.generations.transition != cached_generations.transition) {
            const auto valid_float = [count](std::span<const float> values) {
                return values.size() == count;
            };
            if (!valid_float(update.phase2_x) || !valid_float(update.phase2_y) ||
                !valid_float(update.phase2_z) || !valid_float(update.final_x) ||
                !valid_float(update.final_y) || !valid_float(update.final_z) ||
                update.transition_layers.size() != count ||
                update.layer_z.size() != 4U) {
                throw std::invalid_argument(
                    "CUDA transition control-update count mismatch");
            }
            const auto packed_phase2 = pack_xyz(
                update.phase2_x, update.phase2_y, update.phase2_z);
            const auto packed_final = pack_xyz(
                update.final_x, update.final_y, update.final_z);
            upload_device(
                phase2_targets, packed_phase2.data(), packed_phase2.size(),
                "upload changed simulation phase2 targets");
            upload_device(
                final_targets, packed_final.data(), packed_final.size(),
                "upload changed simulation final targets");
            upload_device(
                transition_layers, update.transition_layers.data(), count,
                "upload changed simulation transition layers");
            std::vector<unsigned char> active(count,
                update.transition_indices.empty() ? 1U : 0U);
            for (const std::size_t index : update.transition_indices) {
                if (index >= count) {
                    throw std::invalid_argument(
                        "CUDA transition index out of range");
                }
                active[index] = 1U;
            }
            upload_device(
                transition_active, active.data(), count,
                "upload changed simulation transition active mask");
            upload_device(
                device_layer_z, update.layer_z.data(), 4U,
                "upload changed simulation layer altitudes");
            const int phase = static_cast<int>(update.transition_phase);
            upload_device(
                device_transition_phase, &phase, 1U,
                "upload changed simulation transition phase");
            host_transition_phase = update.transition_phase;
            cached_generations.transition = update.generations.transition;
            ++diagnostics.transition_uploads;
            diagnostics.uploaded_bytes += count * (
                6U * sizeof(float) + sizeof(unsigned char));
        }
        if (update.generations.obstacle != cached_generations.obstacle) {
            std::vector<cuda::DeviceObstacle> packed;
            packed.reserve(update.obstacles.size());
            for (const auto& obstacle : update.obstacles) {
                packed.push_back({
                    static_cast<int>(obstacle.type),
                    obstacle.center.x, obstacle.center.y, obstacle.center.z,
                    obstacle.extents.x, obstacle.extents.y, obstacle.extents.z,
                    obstacle.radius, obstacle.half_height});
            }
            if (packed.size() > obstacle_capacity) {
                cudaFree(obstacles);
                obstacles = nullptr;
                allocate_device(
                    obstacles, packed.size(),
                    "cudaMalloc simulation obstacles");
                obstacle_capacity = packed.size();
            }
            upload_device(
                obstacles, packed.data(), packed.size(),
                "upload changed simulation obstacles");
            obstacle_count = packed.size();
            cached_generations.obstacle = update.generations.obstacle;
            ++diagnostics.obstacle_uploads;
            diagnostics.uploaded_bytes +=
                packed.size() * sizeof(cuda::DeviceObstacle);
        }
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
        launch.obstacles = obstacles;
        launch.obstacle_count = obstacle_count;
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

    void detect_crashes() {
        if (config.num_drones == 0U) return;
        check_cuda(cudaMemset(
            crash_candidates, 0,
            config.num_drones * sizeof(unsigned char)),
            "clear CUDA crash candidates");
        if (search == NeighborSearch::spatial_grid && grid != nullptr) {
            grid->build(positions);
        }
        cuda::CrashLaunch launch;
        launch.positions = positions;
        launch.velocities = velocities;
        launch.velocity_commands = velocity_commands;
        launch.motors = motors;
        launch.armed = armed;
        launch.crashed = crashed;
        launch.candidates = crash_candidates;
        launch.count = config.num_drones;
        launch.collision_radius = config.collision_radius;
        launch.use_grid = search == NeighborSearch::spatial_grid;
        if (launch.use_grid) {
            launch.cell_size = grid->cell_size();
            launch.bucket_count = grid->bucket_count();
            launch.grid_offsets = grid->offsets();
            launch.sorted_grid_keys = grid->sorted_keys();
        }
        launch.obstacles = obstacles;
        launch.obstacle_count = obstacle_count;
        cuda::launch_crash_candidate_apply(launch);
        check_cuda(cudaGetLastError(), "launch CUDA crash candidate/apply");
    }

    void advance_transition() {
        cuda::TransitionLaunch launch;
        launch.positions = positions;
        launch.targets = targets;
        launch.crashed = crashed;
        launch.phase2_targets = phase2_targets;
        launch.final_targets = final_targets;
        launch.transition_layers = transition_layers;
        launch.active = transition_active;
        launch.layer_z = device_layer_z;
        launch.phase = device_transition_phase;
        launch.count = config.num_drones;
        cuda::launch_transition_advance(launch);
        check_cuda(cudaGetLastError(), "launch CUDA transition advance");
        int phase = 0;
        download_device(
            &phase, device_transition_phase, 1U,
            "download simulation transition phase");
        host_transition_phase = static_cast<TransitionPhase>(phase);
    }

    [[nodiscard]] CompletionResult completion(
        std::span<const std::size_t> indices, const CompletionGate& gate,
        bool transition_active) {
        CompletionResult result;
        if (gate.kind == CompletionGateKind::immediate) {
            result.saw_active = !indices.empty();
            result.reached = result.saw_active;
            return result;
        }
        if (indices.empty() || config.num_drones == 0U) return result;

        if (cached_completion_indices.size() != indices.size() ||
            !std::equal(indices.begin(), indices.end(),
                        cached_completion_indices.begin())) {
            cached_completion_indices.assign(indices.begin(), indices.end());
            for (std::size_t entry = 0; entry < indices.size(); ++entry) {
                completion_index_scratch[entry] =
                    static_cast<std::uint32_t>(indices[entry]);
            }
            upload_device(
                completion_indices, completion_index_scratch.data(),
                indices.size(), "upload completion indices");
        }

        check_cuda(
            cudaMemset(completion_flags, 0, 2U * sizeof(unsigned int)),
            "clear completion flags");
        cuda::CompletionLaunch launch;
        launch.positions = positions;
        launch.targets = targets;
        launch.armed = armed;
        launch.crashed = crashed;
        launch.indices = completion_indices;
        launch.index_count = indices.size();
        launch.count = config.num_drones;
        launch.kind = static_cast<int>(gate.kind);
        launch.altitude = gate.altitude;
        launch.position_tolerance = gate.position_tolerance;
        launch.altitude_tolerance = gate.altitude_tolerance;
        launch.include_unarmed = gate.include_unarmed;
        launch.flags = completion_flags;
        cuda::launch_completion_reduction(launch);
        check_cuda(cudaGetLastError(), "launch completion reduction");

        std::array<unsigned int, 2> flags{};
        download_device(
            flags.data(), completion_flags, 2U, "download completion flags");
        result.saw_active = flags[0] != 0U;
        if (gate.kind == CompletionGateKind::transition && transition_active) {
            return result;
        }
        result.reached = result.saw_active && flags[1] == 0U;
        return result;
    }

    void begin_state_readback() {
        if (config.num_drones == 0U) return;
        ReadbackStaging& staging = readback[readback_write];
        // A copy is already outstanding in this slot; starting another would
        // overwrite data the consumer has not taken yet.
        if (staging.in_flight) return;
        const std::size_t count = config.num_drones;
        const auto stage = [&](auto* host, const auto* device,
                               std::size_t elements, const char* operation) {
            check_cuda(cudaMemcpyAsync(
                host, device, elements * sizeof(*host),
                cudaMemcpyDeviceToHost, readback_stream), operation);
        };
        stage(staging.positions, positions, count * 3U, "stage readback positions");
        stage(staging.velocities, velocities, count * 3U, "stage readback velocities");
        stage(staging.targets, targets, count * 3U, "stage readback targets");
        stage(staging.motors, motors, count * 4U, "stage readback motors");
        stage(staging.roll, roll, count, "stage readback roll");
        stage(staging.pitch, pitch, count, "stage readback pitch");
        stage(staging.yaw, yaw, count, "stage readback yaw");
        stage(staging.battery, battery, count, "stage readback battery");
        stage(staging.health, health, count, "stage readback health");
        stage(staging.armed, armed, count, "stage readback armed");
        stage(staging.crashed, crashed, count, "stage readback crashed");
        check_cuda(
            cudaEventRecord(staging.event, readback_stream),
            "record simulation readback event");
        staging.in_flight = true;
    }

    [[nodiscard]] bool state_readback_ready() const noexcept {
        const ReadbackStaging& staging = readback[readback_write];
        if (!staging.in_flight) return false;
        return cudaEventQuery(staging.event) == cudaSuccess;
    }

    [[nodiscard]] const SwarmState& finish_state_readback() {
        if (!state_readback_ready()) return published_snapshot;
        ReadbackStaging& staging = readback[readback_write];
        const std::size_t count = config.num_drones;
        for (std::size_t i = 0; i < count; ++i) {
            published_snapshot.x[i] = staging.positions[i * 3U];
            published_snapshot.y[i] = staging.positions[i * 3U + 1U];
            published_snapshot.z[i] = staging.positions[i * 3U + 2U];
            published_snapshot.vx[i] = staging.velocities[i * 3U];
            published_snapshot.vy[i] = staging.velocities[i * 3U + 1U];
            published_snapshot.vz[i] = staging.velocities[i * 3U + 2U];
            published_snapshot.target_x[i] = staging.targets[i * 3U];
            published_snapshot.target_y[i] = staging.targets[i * 3U + 1U];
            published_snapshot.target_z[i] = staging.targets[i * 3U + 2U];
            published_snapshot.motor_0[i] = staging.motors[i * 4U];
            published_snapshot.motor_1[i] = staging.motors[i * 4U + 1U];
            published_snapshot.motor_2[i] = staging.motors[i * 4U + 2U];
            published_snapshot.motor_3[i] = staging.motors[i * 4U + 3U];
            published_snapshot.roll[i] = staging.roll[i];
            published_snapshot.pitch[i] = staging.pitch[i];
            published_snapshot.yaw[i] = staging.yaw[i];
            published_snapshot.battery[i] = staging.battery[i];
            published_snapshot.health[i] = staging.health[i];
            published_snapshot.armed[i] = staging.armed[i];
            published_snapshot.crashed[i] = staging.crashed[i];
        }
        staging.in_flight = false;
        // Alternate slots so the next copy cannot land in the set that was
        // just consumed while a reader still holds the published snapshot.
        readback_write ^= 1U;
        published_valid = true;
        return published_snapshot;
    }

    [[nodiscard]] const SwarmState* latest_snapshot() const noexcept {
        return published_valid ? &published_snapshot : nullptr;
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
    std::vector<float> host_speed_limits;
    std::vector<float> host_cruise_altitudes;
    std::unique_ptr<cuda::SimulationGrid> grid;
    CudaSimulationDiagnostics diagnostics;
    ControlGenerations cached_generations;
    TransitionPhase host_transition_phase = TransitionPhase::none;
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
    cuda::DeviceObstacle* obstacles = nullptr;
    std::size_t obstacle_capacity = 0U;
    std::size_t obstacle_count = 0U;
    unsigned char* transition_active = nullptr;
    float* device_layer_z = nullptr;
    int* device_transition_phase = nullptr;
    std::uint32_t* completion_indices = nullptr;
    unsigned int* completion_flags = nullptr;
    // Uploading the index list only when it changes keeps a multi-tick command
    // from re-sending an identical list across the bus every control tick.
    std::vector<std::size_t> cached_completion_indices;
    std::vector<std::uint32_t> completion_index_scratch;
    std::array<ReadbackStaging, 2> readback{};
    cudaStream_t readback_stream = nullptr;
    std::size_t readback_write = 0U;
    SwarmState published_snapshot;
    bool published_valid = false;
};

CudaSimulationBackend::CudaSimulationBackend(
    const SimulationConfig& config, NeighborSearch neighbor_search)
    : impl_(std::make_unique<Impl>(config, neighbor_search)) {}

CudaSimulationBackend::~CudaSimulationBackend() = default;

void CudaSimulationBackend::reset(const SwarmState& initial_state) {
    impl_->reset(initial_state);
}

void CudaSimulationBackend::apply_control_updates(const ControlUpdate& update) {
    impl_->apply_control_updates(update);
}

void CudaSimulationBackend::step(const SimulationStepInput& input) {
    impl_->upload_speed_limits(input.speed_limits);
    impl_->compute_control();
    impl_->run_physics(input.physics_dt, input.physics_substeps);
    impl_->detect_crashes();
    impl_->advance_transition();
}

CompletionResult CudaSimulationBackend::completion(
    std::span<const std::size_t> indices, const CompletionGate& gate,
    bool transition_active) const {
    return impl_->completion(indices, gate, transition_active);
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

TransitionPhase CudaSimulationBackend::transition_phase() const noexcept {
    return impl_->host_transition_phase;
}

void CudaSimulationBackend::begin_state_readback() {
    impl_->begin_state_readback();
}

bool CudaSimulationBackend::state_readback_ready() const noexcept {
    return impl_->state_readback_ready();
}

const SwarmState& CudaSimulationBackend::finish_state_readback() {
    return impl_->finish_state_readback();
}

const SwarmState* CudaSimulationBackend::latest_snapshot() const noexcept {
    return impl_->latest_snapshot();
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

void CudaSimulationBackend::detect_crashes_for_test() {
    impl_->detect_crashes();
}

void CudaSimulationBackend::advance_transition_for_test() {
    impl_->advance_transition();
}

TransitionPhase CudaSimulationBackend::transition_phase_for_test()
    const noexcept {
    return impl_->host_transition_phase;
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
