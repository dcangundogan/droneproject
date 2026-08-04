#pragma once

#include <cstddef>

#include <cuda_runtime_api.h>

namespace drone::cuda {

struct SwarmStepParameters {
    float separation_radius = 1.0F;
    float cohesion_radius = 2.0F;
    float alignment_radius = 2.0F;
    float separation_weight = 1.0F;
    float cohesion_weight = 1.0F;
    float alignment_weight = 1.0F;
    float target_weight = 0.5F;
    float dt = 0.02F;
    float maximum_velocity = 10.0F;
    float target_x = 0.0F;
    float target_y = 0.0F;
    float target_z = 0.0F;
};

struct ApfParameters {
    float avoidance_radius = 6.0F;
    float repulsion_gain = 20.0F;
    float maximum_velocity = 5.0F;
    float approach_boost = 1.5F;
    float safe_distance_floor = 0.05F;
};

void launch_swarm_step(
    const float* positions, const float* velocities, float* new_velocities,
    std::size_t count, const SwarmStepParameters& parameters,
    cudaStream_t stream = nullptr
);
void launch_commit_and_integrate(
    float* positions, float* velocities, const float* new_velocities,
    std::size_t count, float dt, cudaStream_t stream = nullptr
);
void launch_apf_repulsion(
    const float* positions, const float* velocities, float* output,
    std::size_t count, const ApfParameters& parameters,
    cudaStream_t stream = nullptr
);

}  // namespace drone::cuda
