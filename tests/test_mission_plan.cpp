#include "control/mission_plan.hpp"

#include "sim/simulation.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <limits>

TEST_CASE("R9 mission waypoints are bounded, editable, and ordered",
          "[r9][mission]") {
    drone::MissionPlan plan;
    REQUIRE_FALSE(plan.append({0.0F, 0.0F, 0.0F, 2.0F}));
    REQUIRE_FALSE(plan.append({
        std::numeric_limits<float>::quiet_NaN(), 0.0F, 8.0F, 2.0F}));
    REQUIRE(plan.append({10.0F, 20.0F, 8.0F, 2.0F}));
    REQUIRE(plan.append({30.0F, 40.0F, 12.0F, 4.0F}));
    REQUIRE(plan.move(1, 0));
    REQUIRE(plan.waypoints()[0].x == 30.0F);
    REQUIRE(plan.update(0, {31.0F, 41.0F, 14.0F, 3.0F}));
    REQUIRE(plan.waypoints()[0].altitude == 14.0F);
    REQUIRE(plan.erase(1));
    REQUIRE(plan.waypoints().size() == 1);
}

TEST_CASE("R9 mission submission is atomic and snapshots targets",
          "[r9][mission][commands]") {
    drone::MissionPlan plan;
    REQUIRE(plan.append({10.0F, 20.0F, 8.0F, 2.0F}));
    REQUIRE(plan.append({30.0F, 40.0F, 9.0F, 3.0F}));
    drone::CommandCenter center;
    std::array<std::size_t, 2> selection{1, 3};
    const drone::CommandTarget target{
        drone::CommandTargetKind::selection, 0, 0};
    const auto ids = plan.execute(center, target, selection, 4, 5.0);
    REQUIRE(ids.has_value());
    REQUIRE(ids->size() == 4);
    REQUIRE(center.history().size() == 4);
    REQUIRE(center.history()[0].type == drone::CommandType::set_speed);
    REQUIRE(center.history()[1].type == drone::CommandType::move_to);
    REQUIRE(center.history()[1].parameters.x == 10.0F);
    REQUIRE(center.history()[3].parameters.x == 30.0F);
    REQUIRE(center.history()[3].affected_count == 2);

    selection = {0, 2};
    drone::Simulation simulation(4);
    center.tick(simulation, 5.0);
    center.tick(simulation, 5.02);
    REQUIRE(simulation.speed_limit(1) == 2.0F);
    REQUIRE(simulation.speed_limit(3) == 2.0F);
    REQUIRE(simulation.speed_limit(0) != 2.0F);
}

TEST_CASE("R9 waypoint movement waits on the existing completion gate",
          "[r9][mission][commands]") {
    drone::MissionPlan plan;
    REQUIRE(plan.append({25.0F, -10.0F, 8.0F, 3.0F}));
    drone::CommandCenter center;
    drone::Simulation simulation(1);
    simulation.mutable_state().armed[0] = 1U;
    const float initial_x = simulation.state().x[0];
    const auto ids = plan.execute(
        center, {drone::CommandTargetKind::all, 0, 0}, {}, 1, 0.0);
    REQUIRE(ids.has_value());

    center.tick(simulation, 0.0);   // speed starts
    center.tick(simulation, 0.02);  // speed completes
    center.tick(simulation, 0.04);  // move starts and writes targets only
    REQUIRE(simulation.state().x[0] == initial_x);
    REQUIRE(simulation.state().target_x[0] == 25.0F);
    REQUIRE(center.history()[1].status == drone::CommandStatus::executing);

    simulation.mutable_state().x[0] = 25.0F;
    simulation.mutable_state().y[0] = -10.0F;
    simulation.mutable_state().z[0] = 8.0F;
    center.tick(simulation, 0.06);
    REQUIRE(center.history()[1].status == drone::CommandStatus::completed);
}

TEST_CASE("R9 oversized mission leaves the queue unchanged",
          "[r9][mission][commands]") {
    drone::CommandCenter center;
    drone::CommandRequest fill{
        drone::CommandType::set_speed, {}, {.value = 2.0F}};
    for (std::size_t index = 0; index < 63; ++index) {
        REQUIRE(center.issue(fill, {}, 2, 0.0).has_value());
    }
    drone::MissionPlan plan;
    REQUIRE(plan.append({1.0F, 2.0F, 8.0F, 2.0F}));
    const std::size_t before = center.history().size();
    REQUIRE_FALSE(plan.execute(center, {}, {}, 2, 0.0).has_value());
    REQUIRE(center.history().size() == before);
}

TEST_CASE("R9 group mission advances waypoint gates without teleporting",
          "[r9][mission][groups]") {
    drone::Simulation simulation(4);
    auto& state = simulation.mutable_state();
    for (std::size_t index = 0; index < state.size(); ++index) {
        state.armed[index] = 1U;
        state.z[index] = 8.0F;
        state.target_z[index] = 8.0F;
    }
    drone::CommandCenter center;
    const auto group_id = center.groups().create("Survey pair");
    REQUIRE(group_id.has_value());
    const std::array<std::size_t, 2> members{0, 2};
    REQUIRE(center.groups().assign(*group_id, members, state.size()));

    drone::MissionPlan plan;
    REQUIRE(plan.append({8.0F, 4.0F, 8.0F, 2.0F}));
    REQUIRE(plan.append({14.0F, -3.0F, 9.0F, 3.0F}));
    const auto ids = plan.execute(
        center, {drone::CommandTargetKind::group, *group_id, 0}, {},
        state.size(), 0.0);
    REQUIRE(ids.has_value());
    REQUIRE(ids->size() == 4);

    center.tick(simulation, 0.00);  // speed 1 starts
    center.tick(simulation, 0.02);  // speed 1 completes
    const float untouched_target_x = state.target_x[1];
    const float member_x_before = state.x[0];
    center.tick(simulation, 0.04);  // waypoint 1 starts
    REQUIRE(state.x[0] == member_x_before);
    REQUIRE(state.target_x[1] == untouched_target_x);
    const float first_target_x = state.target_x[0];
    for (const std::size_t index : members) {
        state.x[index] = state.target_x[index];
        state.y[index] = state.target_y[index];
        state.z[index] = state.target_z[index];
    }
    center.tick(simulation, 0.06);  // waypoint 1 completes
    center.tick(simulation, 0.08);  // speed 2 starts
    center.tick(simulation, 0.10);  // speed 2 completes
    center.tick(simulation, 0.12);  // waypoint 2 starts
    REQUIRE(state.target_x[0] != first_target_x);
    REQUIRE(state.target_x[1] == untouched_target_x);
    for (const std::size_t index : members) {
        state.x[index] = state.target_x[index];
        state.y[index] = state.target_y[index];
        state.z[index] = state.target_z[index];
    }
    center.tick(simulation, 0.14);
    REQUIRE(center.history()[3].status == drone::CommandStatus::completed);
    REQUIRE(center.pending_count() == 0);
}
