#include "core/ablation.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("P4 ablation names round-trip", "[p4][ablation]") {
    for (const auto* name : {"apf-full", "apf-no-tangent", "apf-no-lookahead",
                             "apf-no-closing-rate", "apf-naive"}) {
        drone::ControllerAblation ablation{};
        REQUIRE(drone::parse_controller_ablation(name, ablation));
        REQUIRE(drone::controller_ablation_name(ablation) == name);
    }
    drone::ControllerAblation unused{};
    REQUIRE_FALSE(drone::parse_controller_ablation("unknown", unused));
    REQUIRE_FALSE(drone::parse_controller_ablation("", unused));
}

TEST_CASE("P4 ablations zero exactly their own knobs", "[p4][ablation]") {
    const drone::SimulationConfig defaults;
    REQUIRE(defaults.obstacle_tangent_gain == 8.0F);
    REQUIRE(defaults.obstacle_lookahead_time == 0.4F);
    REQUIRE(defaults.drone_approach_boost == 1.5F);
    REQUIRE(defaults.obstacle_approach_boost == 3.5F);

    auto tangent = defaults;
    drone::apply_controller_ablation(
        tangent, drone::ControllerAblation::apf_no_tangent);
    REQUIRE(tangent.obstacle_tangent_gain == 0.0F);
    REQUIRE(tangent.obstacle_lookahead_time == defaults.obstacle_lookahead_time);
    REQUIRE(tangent.drone_approach_boost == defaults.drone_approach_boost);
    REQUIRE(tangent.obstacle_approach_boost == defaults.obstacle_approach_boost);

    auto lookahead = defaults;
    drone::apply_controller_ablation(
        lookahead, drone::ControllerAblation::apf_no_lookahead);
    REQUIRE(lookahead.obstacle_lookahead_time == 0.0F);
    REQUIRE(lookahead.obstacle_tangent_gain == defaults.obstacle_tangent_gain);

    auto closing = defaults;
    drone::apply_controller_ablation(
        closing, drone::ControllerAblation::apf_no_closing_rate);
    REQUIRE(closing.drone_approach_boost == 0.0F);
    REQUIRE(closing.obstacle_approach_boost == 0.0F);
    REQUIRE(closing.obstacle_tangent_gain == defaults.obstacle_tangent_gain);
    REQUIRE(closing.obstacle_lookahead_time == defaults.obstacle_lookahead_time);
}

TEST_CASE("P4 apf-naive is exactly the composition of the three ablations",
          "[p4][ablation]") {
    drone::SimulationConfig composed;
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_tangent);
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_lookahead);
    drone::apply_controller_ablation(
        composed, drone::ControllerAblation::apf_no_closing_rate);

    drone::SimulationConfig naive;
    drone::apply_controller_ablation(
        naive, drone::ControllerAblation::apf_naive);

    REQUIRE(naive.obstacle_tangent_gain == composed.obstacle_tangent_gain);
    REQUIRE(naive.obstacle_lookahead_time == composed.obstacle_lookahead_time);
    REQUIRE(naive.drone_approach_boost == composed.drone_approach_boost);
    REQUIRE(naive.obstacle_approach_boost == composed.obstacle_approach_boost);
    // Nothing outside the four knobs may move.
    const drone::SimulationConfig defaults;
    REQUIRE(naive.apf_repulsion_gain == defaults.apf_repulsion_gain);
    REQUIRE(naive.obstacle_repulsion_gain == defaults.obstacle_repulsion_gain);
    REQUIRE(naive.avoidance_radius == defaults.avoidance_radius);
    REQUIRE(naive.obstacle_avoidance_margin == defaults.obstacle_avoidance_margin);
    REQUIRE(naive.collision_radius == defaults.collision_radius);
}

TEST_CASE("P4 Simulation carries the ablation into its config",
          "[p4][ablation]") {
    drone::Simulation full(8);
    REQUIRE(full.config().obstacle_tangent_gain == 8.0F);

    drone::Simulation naive(
        8, drone::BackendKind::cpu_parallel,
        drone::NeighborSearch::spatial_grid, 42U,
        drone::ControllerAblation::apf_naive);
    REQUIRE(naive.config().obstacle_tangent_gain == 0.0F);
    REQUIRE(naive.config().obstacle_lookahead_time == 0.0F);
    REQUIRE(naive.config().drone_approach_boost == 0.0F);
    REQUIRE(naive.config().obstacle_approach_boost == 0.0F);
}
