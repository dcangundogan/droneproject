#include "cuda/simulation_backend_cuda.hpp"
#include "sim/controller.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include <cuda_runtime_api.h>
#include <catch2/catch_test_macros.hpp>

namespace {

bool cuda_available() {
    int count = 0;
    return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

drone::ControlUpdate update_for(
    const drone::SwarmState& state,
    std::span<const float> speeds,
    std::span<const drone::Obstacle> obstacles,
    drone::ControlGenerations generations) {
    drone::ControlUpdate update;
    update.state = &state;
    update.speed_limits = speeds;
    update.obstacles = obstacles;
    update.generations = generations;
    return update;
}

}  // namespace

TEST_CASE("P3 uploads are generation controlled", "[p3][cuda][uploads]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::SimulationConfig config;
    config.num_drones = 2;
    drone::PhysicsEngine initial(config);
    std::array speeds{config.max_velocity_xy, config.max_velocity_xy};
    std::vector<drone::Obstacle> obstacles;
    auto cuda = drone::make_cuda_simulation_backend(
        config, drone::NeighborSearch::all_pairs);
    cuda->reset(initial.state());
    const auto reset = cuda->diagnostics_for_test();
    REQUIRE(reset.target_uploads == 1U);
    REQUIRE(reset.speed_uploads == 1U);

    const drone::ControlGenerations baseline{};
    for (int tick = 0; tick < 10; ++tick) {
        cuda->apply_control_updates(update_for(
            initial.state(), speeds, obstacles, baseline));
    }
    REQUIRE(cuda->diagnostics_for_test().target_uploads == reset.target_uploads);
    REQUIRE(cuda->diagnostics_for_test().speed_uploads == reset.speed_uploads);
    REQUIRE(cuda->diagnostics_for_test().obstacle_uploads == reset.obstacle_uploads);

    obstacles.push_back(drone::Obstacle::box({4.0F, 4.0F, 1.0F},
                                              {2.0F, 2.0F, 1.0F}));
    auto obstacle_generation = baseline;
    obstacle_generation.obstacle = 1U;
    cuda->apply_control_updates(update_for(
        initial.state(), speeds, obstacles, obstacle_generation));
    cuda->apply_control_updates(update_for(
        initial.state(), speeds, obstacles, obstacle_generation));
    REQUIRE(cuda->diagnostics_for_test().obstacle_uploads ==
            reset.obstacle_uploads + 1U);

    auto target_generation = obstacle_generation;
    target_generation.target = 1U;
    cuda->apply_control_updates(update_for(
        initial.state(), speeds, obstacles, target_generation));
    REQUIRE(cuda->diagnostics_for_test().target_uploads ==
            reset.target_uploads + 1U);
    REQUIRE(cuda->diagnostics_for_test().speed_uploads == reset.speed_uploads);
}

TEST_CASE("P3 facade changes only declared control generations",
          "[p3][cuda][uploads][facade]") {
    drone::Simulation simulation(4);
    const auto initial = simulation.control_generations_for_test();
    simulation.set_waypoint(10.0F, 20.0F, 5.0F);
    const auto waypoint = simulation.control_generations_for_test();
    REQUIRE(waypoint.target == initial.target + 1U);
    REQUIRE(waypoint.speed == initial.speed);
    REQUIRE(waypoint.transition == initial.transition);

    const std::array<std::size_t, 1> one{0U};
    simulation.set_speed_limit(one, 2.0F);
    const auto speed = simulation.control_generations_for_test();
    REQUIRE(speed.speed == waypoint.speed + 1U);
    REQUIRE(speed.target == waypoint.target);

    simulation.formation_circle(12.0F);
    const auto formation = simulation.control_generations_for_test();
    REQUIRE(formation.target == speed.target + 1U);
    REQUIRE(formation.transition == speed.transition + 1U);

    simulation.set_obstacles({
        drone::Obstacle::cylinder({3.0F, 7.0F, 0.0F}, 2.0F, 6.0F)});
    const auto obstacle = simulation.control_generations_for_test();
    REQUIRE(obstacle.obstacle == formation.obstacle + 1U);
    REQUIRE(obstacle.target == formation.target);
}

TEST_CASE("P3 obstacle controller preserves strict CPU expression order",
          "[p3][cuda][obstacle][controller]") {
    if (!cuda_available()) SKIP("CUDA runtime/device unavailable");
    drone::SimulationConfig config;
    config.num_drones = 1;
    drone::PhysicsEngine fixture(config);
    auto& state = fixture.state();
    state.x[0] = 3.0F;
    state.y[0] = 0.25F;
    state.z[0] = 1.0F;
    state.vx[0] = -2.0F;
    state.vy[0] = 0.4F;
    state.vz[0] = 0.1F;
    state.target_x[0] = -8.0F;
    state.target_y[0] = 4.0F;
    state.target_z[0] = 1.0F;
    const std::array speeds{config.max_velocity_xy};

    const std::array fixtures{
        drone::Obstacle::sphere({0.0F, 0.0F, 1.0F}, 1.5F),
        drone::Obstacle::cylinder({0.0F, 0.0F, 2.0F}, 1.5F, 4.0F),
        drone::Obstacle::box({0.0F, 0.0F, 1.0F}, {1.5F, 2.0F, 1.0F})};
    for (const auto& obstacle : fixtures) {
        INFO("obstacle type " << static_cast<int>(obstacle.type));
        drone::ControllerCpu cpu(config, drone::NeighborSearch::all_pairs);
        cpu.set_obstacles(std::span{&obstacle, 1U});
        cpu.compute(state, fixture.velocity_commands(), 0.02F, speeds);

        auto cuda = drone::make_cuda_simulation_backend(
            config, drone::NeighborSearch::all_pairs);
        cuda->reset(state);
        drone::ControlGenerations generations;
        generations.obstacle = 1U;
        cuda->apply_control_updates(update_for(
            state, speeds, std::span{&obstacle, 1U}, generations));
        cuda->compute_control_for_test();
        const auto commands = cuda->download_velocity_commands_for_test();
        REQUIRE(cudaDeviceSynchronize() == cudaSuccess);
        REQUIRE(std::abs(commands[0] - fixture.velocity_commands().x[0]) <= 1.0e-6F);
        REQUIRE(std::abs(commands[1] - fixture.velocity_commands().y[0]) <= 1.0e-6F);
        REQUIRE(std::abs(commands[2] - fixture.velocity_commands().z[0]) <= 1.0e-6F);
    }

    const auto compare_case = [&](std::span<const drone::Obstacle> obstacles) {
        drone::VelocityCommands cpu_commands;
        cpu_commands.resize(1U);
        drone::ControllerCpu cpu(config, drone::NeighborSearch::all_pairs);
        cpu.set_obstacles(obstacles);
        cpu.compute(state, cpu_commands, 0.02F, speeds);
        auto cuda = drone::make_cuda_simulation_backend(
            config, drone::NeighborSearch::all_pairs);
        cuda->reset(state);
        drone::ControlGenerations generations;
        generations.obstacle = 1U;
        cuda->apply_control_updates(update_for(
            state, speeds, obstacles, generations));
        cuda->compute_control_for_test();
        const auto commands = cuda->download_velocity_commands_for_test();
        REQUIRE(std::abs(commands[0] - cpu_commands.x[0]) <= 1.0e-6F);
        REQUIRE(std::abs(commands[1] - cpu_commands.y[0]) <= 1.0e-6F);
        REQUIRE(std::abs(commands[2] - cpu_commands.z[0]) <= 1.0e-6F);
    };

    const std::array sphere{
        drone::Obstacle::sphere({0.0F, 0.0F, 1.0F}, 1.5F)};
    state.x[0] = 0.25F;  // Penetration evacuation.
    state.y[0] = 0.0F;
    compare_case(sphere);
    state.x[0] = 0.5F;   // Roof adjustment while already above the roof.
    state.z[0] = 4.0F;
    state.target_z[0] = 0.5F;
    compare_case(sphere);
    state.x[0] = 3.0F;   // Degenerate tangent invokes velocity-signed fallback.
    state.z[0] = 1.0F;
    state.target_x[0] = -4.0F;
    state.target_y[0] = 0.0F;
    state.vy[0] = -0.4F;
    compare_case(sphere);

    const std::array ordered{
        drone::Obstacle::sphere({0.0F, 0.0F, 1.0F}, 1.5F),
        drone::Obstacle::box({5.0F, 1.0F, 1.0F}, {1.0F, 2.0F, 1.0F})};
    compare_case(ordered);  // Accumulation retains published obstacle order.
}
