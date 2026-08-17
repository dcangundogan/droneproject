#include "control/command_center.hpp"
#include "control/group_registry.hpp"
#include "render/selection_state.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <vector>

TEST_CASE("R8 groups are bounded index sets with stable identity", "[r8][groups]") {
    drone::GroupRegistry groups;
    const auto alpha = groups.create("Alpha", 0xFF00FFFFU);
    REQUIRE(alpha.has_value());
    REQUIRE_FALSE(groups.create("Alpha").has_value());
    REQUIRE(groups.assign(*alpha, std::array<std::size_t, 4>{3, 1, 3, 99}, 8));
    REQUIRE(groups.find(*alpha)->indices == std::vector<std::size_t>{1, 3});
    REQUIRE(groups.rename(*alpha, "Survey"));
    REQUIRE(groups.memberships(3) == std::vector<drone::GroupId>{*alpha});
    groups.trim(3);
    REQUIRE(groups.find(*alpha)->indices == std::vector<std::size_t>{1});
    REQUIRE(groups.unassign(*alpha, std::array<std::size_t, 1>{1}));
    REQUIRE(groups.find(*alpha)->indices.empty());
    REQUIRE(groups.erase(*alpha));
    REQUIRE(groups.find(*alpha) == nullptr);
}

TEST_CASE("R8 selecting a group synchronizes the shared selection", "[r8][groups]") {
    drone::GroupRegistry groups;
    const auto id = groups.create("Inspection");
    REQUIRE(id.has_value());
    REQUIRE(groups.assign(*id, std::array<std::size_t, 4>{7, 2, 5, 2}, 10));

    drone::render::SelectionState selection;
    const auto revision = selection.revision();
    selection.set(groups.find(*id)->indices);

    REQUIRE(selection.indices().size() == 3);
    REQUIRE(selection.indices()[0] == 2);
    REQUIRE(selection.indices()[1] == 5);
    REQUIRE(selection.indices()[2] == 7);
    REQUIRE(selection.primary() == 7);
    REQUIRE(selection.revision() == revision + 1);
}

TEST_CASE("R8 command queue preserves lifecycle and serial ordering",
          "[r8][commands]") {
    drone::Simulation simulation(3);
    drone::CommandCenter center;
    drone::CommandRequest first{
        drone::CommandType::set_speed, {}, {.value = 3.0F}};
    drone::CommandRequest second{
        drone::CommandType::set_speed, {}, {.value = 4.0F}};
    REQUIRE(center.issue(first, {}, 3, 1.0).has_value());
    REQUIRE(center.issue(second, {}, 3, 1.0).has_value());
    REQUIRE(center.history()[0].status == drone::CommandStatus::queued);
    REQUIRE(center.history()[1].status == drone::CommandStatus::queued);

    center.tick(simulation, 1.0);
    REQUIRE(center.history()[0].status == drone::CommandStatus::executing);
    REQUIRE(center.history()[1].status == drone::CommandStatus::queued);
    center.tick(simulation, 1.02);
    REQUIRE(center.history()[0].status == drone::CommandStatus::completed);
    center.tick(simulation, 1.04);
    REQUIRE(center.history()[1].status == drone::CommandStatus::executing);
    center.tick(simulation, 1.06);
    REQUIRE(center.history()[1].status == drone::CommandStatus::completed);
}

TEST_CASE("R8 targets are immutable snapshots at issue time", "[r8][targets]") {
    drone::Simulation simulation(4);
    drone::CommandCenter center;
    std::vector<std::size_t> selection{1};
    drone::CommandRequest request{
        drone::CommandType::set_speed,
        {drone::CommandTargetKind::selection, 0, 0},
        {.value = 2.5F}};
    REQUIRE(center.issue(request, selection, 4, 0.0).has_value());
    selection[0] = 3;
    center.tick(simulation, 0.0);
    center.tick(simulation, 0.02);
    REQUIRE(simulation.speed_limit(1) == Catch::Approx(2.5F));
    REQUIRE(simulation.speed_limit(3) != Catch::Approx(2.5F));
    REQUIRE(center.history().back().target_label == "Current selection");
    REQUIRE(center.history().back().affected_count == 1);
}

TEST_CASE("R8 failed gates retain bounded command history", "[r8][commands]") {
    drone::Simulation simulation(1);
    simulation.mutable_state().armed[0] = 1U;
    drone::CommandCenter center;
    drone::CommandRequest move{
        drone::CommandType::move_to, {}, {.x = 100.0F, .y = 0.0F, .z = 8.0F}};
    REQUIRE(center.issue(move, {}, 1, 0.0).has_value());
    center.tick(simulation, 0.0);
    center.tick(simulation, 31.0);
    REQUIRE(center.history().back().status == drone::CommandStatus::failed);
    REQUIRE(center.history().back().failure == "completion gate timed out");

    drone::CommandRequest immediate{
        drone::CommandType::set_speed, {}, {.value = 4.0F}};
    for (std::size_t index = 0;
         index < drone::CommandCenter::maximum_history + 10; ++index) {
        REQUIRE(center.issue(immediate, {}, 1, 40.0 + index).has_value());
        center.tick(simulation, 40.0 + index);
        center.tick(simulation, 40.01 + index);
    }
    REQUIRE(center.history().size() == drone::CommandCenter::maximum_history);
    REQUIRE(center.history().front().status == drone::CommandStatus::completed);
}

TEST_CASE("R8 indexed control never mutates untargeted drone state",
          "[r8][simulation]") {
    drone::Simulation simulation(4);
    auto& state = simulation.mutable_state();
    const std::array<std::size_t, 2> target{0, 2};
    const float untouched_x = state.x[1];
    const float untouched_y = state.y[1];
    const float untouched_z = state.z[1];
    const float untouched_target_x = state.target_x[1];
    const float untouched_target_y = state.target_y[1];
    const float untouched_target_z = state.target_z[1];

    simulation.takeoff(target, 8.0F);
    simulation.set_waypoint(target, 20.0F, -10.0F, 8.0F);
    simulation.set_speed_limit(target, 2.0F);
    REQUIRE(state.x[1] == untouched_x);
    REQUIRE(state.y[1] == untouched_y);
    REQUIRE(state.z[1] == untouched_z);
    REQUIRE(state.target_x[1] == untouched_target_x);
    REQUIRE(state.target_y[1] == untouched_target_y);
    REQUIRE(state.target_z[1] == untouched_target_z);
    REQUIRE(simulation.speed_limit(0) == Catch::Approx(2.0F));
    REQUIRE(simulation.speed_limit(1) != Catch::Approx(2.0F));

    simulation.set_formation(target, drone::Simulation::FormationKind::v);
    REQUIRE(simulation.transition_phase() !=
            drone::Simulation::TransitionPhase::none);
    REQUIRE(state.target_x[1] == untouched_target_x);
    REQUIRE(state.target_y[1] == untouched_target_y);
    REQUIRE(state.target_z[1] == untouched_target_z);
}

TEST_CASE("R8 hold and return-home operate through targets", "[r8][simulation]") {
    drone::Simulation simulation(2);
    auto& state = simulation.mutable_state();
    const std::array<std::size_t, 1> target{0};
    const float home_x = state.x[0];
    const float home_y = state.y[0];
    state.x[0] += 12.0F;
    state.y[0] -= 7.0F;
    state.z[0] = 6.0F;
    simulation.hold_position(target);
    REQUIRE(state.target_x[0] == state.x[0]);
    REQUIRE(state.target_y[0] == state.y[0]);
    REQUIRE(state.target_z[0] == state.z[0]);
    simulation.return_home(target);
    REQUIRE(state.target_x[0] == home_x);
    REQUIRE(state.target_y[0] == home_y);
    REQUIRE(state.target_z[0] == Catch::Approx(6.0F));
}
