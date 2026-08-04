#include "cuda/kernels.hpp"

#include <cstdint>

namespace drone::cuda {
namespace {

constexpr int threads_per_block = 256;

__global__ void swarm_step_kernel(
    const float* __restrict__ positions,
    const float* __restrict__ velocities,
    float* __restrict__ new_velocities,
    int count,
    float separation_radius_squared,
    float cohesion_radius_squared,
    float alignment_radius_squared,
    float separation_weight,
    float cohesion_weight,
    float alignment_weight,
    float target_weight,
    float dt,
    float maximum_velocity,
    float target_x,
    float target_y,
    float target_z
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) {
        return;
    }

    const float position_x = positions[i * 3 + 0];
    const float position_y = positions[i * 3 + 1];
    const float position_z = positions[i * 3 + 2];
    const float velocity_x = velocities[i * 3 + 0];
    const float velocity_y = velocities[i * 3 + 1];
    const float velocity_z = velocities[i * 3 + 2];

    float separation_x = 0.0F;
    float separation_y = 0.0F;
    float separation_z = 0.0F;
    float cohesion_x = 0.0F;
    float cohesion_y = 0.0F;
    float cohesion_z = 0.0F;
    int cohesion_count = 0;
    float alignment_x = 0.0F;
    float alignment_y = 0.0F;
    float alignment_z = 0.0F;
    int alignment_count = 0;

    for (int j = 0; j < count; ++j) {
        if (j == i) {
            continue;
        }
        const float dx = position_x - positions[j * 3 + 0];
        const float dy = position_y - positions[j * 3 + 1];
        const float dz = position_z - positions[j * 3 + 2];
        const float distance_squared = dx * dx + dy * dy + dz * dz;
        if (distance_squared < separation_radius_squared &&
            distance_squared > 1.0e-12F) {
            const float distance = sqrtf(distance_squared);
            const float inverse = 1.0F / (distance * distance_squared);
            separation_x += dx * inverse;
            separation_y += dy * inverse;
            separation_z += dz * inverse;
        }
        if (distance_squared < cohesion_radius_squared) {
            cohesion_x += positions[j * 3 + 0];
            cohesion_y += positions[j * 3 + 1];
            cohesion_z += positions[j * 3 + 2];
            ++cohesion_count;
        }
        if (distance_squared < alignment_radius_squared) {
            alignment_x += velocities[j * 3 + 0];
            alignment_y += velocities[j * 3 + 1];
            alignment_z += velocities[j * 3 + 2];
            ++alignment_count;
        }
    }

    float cohesion_command_x = 0.0F;
    float cohesion_command_y = 0.0F;
    float cohesion_command_z = 0.0F;
    if (cohesion_count > 0) {
        const float inverse_count = 1.0F / static_cast<float>(cohesion_count);
        cohesion_command_x = cohesion_x * inverse_count - position_x;
        cohesion_command_y = cohesion_y * inverse_count - position_y;
        cohesion_command_z = cohesion_z * inverse_count - position_z;
    }
    if (alignment_count > 0) {
        const float inverse_count = 1.0F / static_cast<float>(alignment_count);
        alignment_x *= inverse_count;
        alignment_y *= inverse_count;
        alignment_z *= inverse_count;
    }

    const float acceleration_x = separation_weight * separation_x +
        cohesion_weight * cohesion_command_x + alignment_weight * alignment_x +
        target_weight * (target_x - position_x);
    const float acceleration_y = separation_weight * separation_y +
        cohesion_weight * cohesion_command_y + alignment_weight * alignment_y +
        target_weight * (target_y - position_y);
    const float acceleration_z = separation_weight * separation_z +
        cohesion_weight * cohesion_command_z + alignment_weight * alignment_z +
        target_weight * (target_z - position_z);
    float new_x = velocity_x + dt * acceleration_x;
    float new_y = velocity_y + dt * acceleration_y;
    float new_z = velocity_z + dt * acceleration_z;
    const float speed_squared = new_x * new_x + new_y * new_y + new_z * new_z;
    if (speed_squared > maximum_velocity * maximum_velocity &&
        speed_squared > 0.0F) {
        const float scale = maximum_velocity * rsqrtf(speed_squared);
        new_x *= scale;
        new_y *= scale;
        new_z *= scale;
    }
    new_velocities[i * 3 + 0] = new_x;
    new_velocities[i * 3 + 1] = new_y;
    new_velocities[i * 3 + 2] = new_z;
}

__global__ void commit_and_integrate_kernel(
    float* __restrict__ positions,
    float* __restrict__ velocities,
    const float* __restrict__ new_velocities,
    int count,
    float dt
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) {
        return;
    }
    const float new_x = new_velocities[i * 3 + 0];
    const float new_y = new_velocities[i * 3 + 1];
    const float new_z = new_velocities[i * 3 + 2];
    velocities[i * 3 + 0] = new_x;
    velocities[i * 3 + 1] = new_y;
    velocities[i * 3 + 2] = new_z;
    positions[i * 3 + 0] += dt * new_x;
    positions[i * 3 + 1] += dt * new_y;
    positions[i * 3 + 2] += dt * new_z;
}

__global__ void apf_repulsion_kernel(
    const float* __restrict__ positions,
    const float* __restrict__ velocities,
    float* __restrict__ output,
    int count,
    float avoidance_radius,
    float repulsion_gain,
    float maximum_velocity,
    float approach_boost,
    float safe_distance_floor
) {
    const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (i >= count) {
        return;
    }
    const float position_x = positions[i * 3 + 0];
    const float position_y = positions[i * 3 + 1];
    const float position_z = positions[i * 3 + 2];
    const float velocity_x = velocities[i * 3 + 0];
    const float velocity_y = velocities[i * 3 + 1];
    const float velocity_z = velocities[i * 3 + 2];
    const float inverse_radius = 1.0F / avoidance_radius;
    float result_x = 0.0F;
    float result_y = 0.0F;
    float result_z = 0.0F;
    for (int j = 0; j < count; ++j) {
        if (j == i) {
            continue;
        }
        const float dx = position_x - positions[j * 3 + 0];
        const float dy = position_y - positions[j * 3 + 1];
        const float dz = position_z - positions[j * 3 + 2];
        const float distance = sqrtf(dx * dx + dy * dy + dz * dz);
        if (distance >= avoidance_radius) {
            continue;
        }
        const float safe_distance = distance > safe_distance_floor
            ? distance
            : safe_distance_floor;
        const float inverse_distance = 1.0F / safe_distance;
        float magnitude = repulsion_gain *
            (inverse_distance - inverse_radius) *
            (inverse_distance * inverse_distance);
        const float radial_x = dx / safe_distance;
        const float radial_y = dy / safe_distance;
        const float radial_z = dz / safe_distance;
        float closing = (velocities[j * 3 + 0] - velocity_x) * radial_x +
            (velocities[j * 3 + 1] - velocity_y) * radial_y +
            (velocities[j * 3 + 2] - velocity_z) * radial_z;
        closing = closing > 0.0F ? closing : 0.0F;
        float boost = closing / maximum_velocity;
        boost = boost < 1.0F ? boost : 1.0F;
        magnitude *= 1.0F + approach_boost * boost;
        result_x += radial_x * magnitude;
        result_y += radial_y * magnitude;
        result_z += radial_z * magnitude;
    }
    output[i * 3 + 0] = result_x;
    output[i * 3 + 1] = result_y;
    output[i * 3 + 2] = result_z;
}

int block_count(std::size_t count) {
    return static_cast<int>(
        (count + static_cast<std::size_t>(threads_per_block) - 1U) /
        static_cast<std::size_t>(threads_per_block)
    );
}

}  // namespace

void launch_swarm_step(
    const float* positions, const float* velocities, float* new_velocities,
    std::size_t count, const SwarmStepParameters& parameters,
    cudaStream_t stream
) {
    if (count == 0U) {
        return;
    }
    swarm_step_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        positions, velocities, new_velocities, static_cast<int>(count),
        parameters.separation_radius * parameters.separation_radius,
        parameters.cohesion_radius * parameters.cohesion_radius,
        parameters.alignment_radius * parameters.alignment_radius,
        parameters.separation_weight, parameters.cohesion_weight,
        parameters.alignment_weight, parameters.target_weight,
        parameters.dt, parameters.maximum_velocity,
        parameters.target_x, parameters.target_y, parameters.target_z
    );
}

void launch_commit_and_integrate(
    float* positions, float* velocities, const float* new_velocities,
    std::size_t count, float dt, cudaStream_t stream
) {
    if (count == 0U) {
        return;
    }
    commit_and_integrate_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        positions, velocities, new_velocities, static_cast<int>(count), dt
    );
}

void launch_apf_repulsion(
    const float* positions, const float* velocities, float* output,
    std::size_t count, const ApfParameters& parameters, cudaStream_t stream
) {
    if (count == 0U) {
        return;
    }
    apf_repulsion_kernel<<<block_count(count), threads_per_block, 0, stream>>>(
        positions, velocities, output, static_cast<int>(count),
        parameters.avoidance_radius, parameters.repulsion_gain,
        parameters.maximum_velocity, parameters.approach_boost,
        parameters.safe_distance_floor
    );
}

}  // namespace drone::cuda
