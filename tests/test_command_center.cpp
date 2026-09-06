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

    simulation.set_formation(target, drone::FormationKind::v);
    REQUIRE(simulation.transition_phase() !=
            drone::TransitionPhase::none);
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

TEST_CASE("A1 aborting an active command holds the drones it moved", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    const auto id = center.issue(move, {}, 8, 0.0);
    REQUIRE(id.has_value());
    center.tick(sim, 0.0);              // promotes and executes

    REQUIRE(center.abort(*id, sim, 1.0));
    REQUIRE(center.pending_count() == 0U);

    const auto& record = center.history().back();
    REQUIRE(record.id == *id);
    REQUIRE(record.status == drone::CommandStatus::aborted);
    REQUIRE(record.finished_at == Catch::Approx(1.0));
}

TEST_CASE("A1 abort_all clears the queue and the in-flight command", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    REQUIRE(center.issue(move, {}, 8, 0.0).has_value());
    REQUIRE(center.issue(move, {}, 8, 0.0).has_value());
    center.tick(sim, 0.0);
    REQUIRE(center.pending_count() == 2U);

    center.abort_all(sim, 2.0);
    REQUIRE(center.pending_count() == 0U);
    for (const auto& record : center.history()) {
        REQUIRE(record.status == drone::CommandStatus::aborted);
    }
}

TEST_CASE("A1 aborting an unknown command id reports failure", "[a1][commands]") {
    drone::Simulation sim(4, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    REQUIRE_FALSE(center.abort(9999, sim, 0.0));
}

TEST_CASE("A1 disjoint compares sorted unique index sets", "[a1][commands]") {
    using drone::CommandCenter;
    REQUIRE(CommandCenter::disjoint({0, 1, 2}, {3, 4, 5}));
    REQUIRE(CommandCenter::disjoint({0, 2, 4}, {1, 3, 5}));
    REQUIRE_FALSE(CommandCenter::disjoint({0, 1, 2}, {2, 3, 4}));
    REQUIRE_FALSE(CommandCenter::disjoint({5}, {1, 3, 5, 7}));
    REQUIRE(CommandCenter::disjoint({}, {1, 2, 3}));
    REQUIRE(CommandCenter::disjoint({1, 2, 3}, {}));
    REQUIRE(CommandCenter::disjoint({}, {}));
}

TEST_CASE("A1 an immediate command pre-empts the running one", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0},
        drone::CommandPriority::normal};
    const drone::CommandRequest stop{
        drone::CommandType::hold, {drone::CommandTargetKind::all}, {},
        drone::CommandPriority::immediate};

    const auto moving = center.issue(move, {}, 8, 0.0);
    REQUIRE(moving.has_value());
    center.tick(sim, 0.0);

    const auto holding = center.issue(stop, {}, 8, 1.0);
    REQUIRE(holding.has_value());
    center.tick(sim, 1.0);

    const drone::CommandRecord* moved = nullptr;
    const drone::CommandRecord* held = nullptr;
    for (const auto& record : center.history()) {
        if (record.id == *moving) moved = &record;
        if (record.id == *holding) held = &record;
    }
    REQUIRE(moved != nullptr);
    REQUIRE(held != nullptr);
    REQUIRE(moved->status == drone::CommandStatus::aborted);
    REQUIRE(held->status == drone::CommandStatus::executing);
}

TEST_CASE("A1 an immediate command does not pre-empt another immediate one",
          "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest stop{
        drone::CommandType::hold, {drone::CommandTargetKind::all}, {},
        drone::CommandPriority::immediate};

    const auto find = [&center](std::uint64_t id) -> const drone::CommandRecord* {
        for (const auto& record : center.history()) {
            if (record.id == id) return &record;
        }
        return nullptr;
    };

    const auto first = center.issue(stop, {}, 8, 0.0);
    REQUIRE(first.has_value());
    center.tick(sim, 0.0);              // promotes and executes the first

    const auto second = center.issue(stop, {}, 8, 1.0);
    REQUIRE(second.has_value());
    center.tick(sim, 1.0);

    // Two stop orders serialise in issue order; the second must not cancel
    // the first, which is already holding the drones it was given.
    REQUIRE(find(*first) != nullptr);
    REQUIRE(find(*second) != nullptr);
    REQUIRE(find(*first)->status != drone::CommandStatus::aborted);
    REQUIRE(find(*second)->status == drone::CommandStatus::queued);

    center.tick(sim, 2.0);
    REQUIRE(find(*second)->status == drone::CommandStatus::executing);
}

TEST_CASE("A1 aborted commands do not wedge the bounded history",
          "[a1][commands]") {
    drone::Simulation sim(2, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest hold{
        drone::CommandType::hold, {drone::CommandTargetKind::all}, {}};

    // An aborted record is terminal, so it must be evictable once the history
    // bound is reached. Otherwise cancellation permanently jams issue().
    for (std::size_t index = 0;
         index < drone::CommandCenter::maximum_history + 10; ++index) {
        const auto id = center.issue(hold, {}, 2, static_cast<double>(index));
        REQUIRE(id.has_value());
        REQUIRE(center.abort(*id, sim, static_cast<double>(index)));
    }
    REQUIRE(center.history().size() == drone::CommandCenter::maximum_history);
    REQUIRE(center.history().back().status == drone::CommandStatus::aborted);
}

TEST_CASE("A1 disjoint targets execute concurrently", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const auto alpha = center.groups().create("Alpha");
    const auto bravo = center.groups().create("Bravo");
    REQUIRE(alpha.has_value());
    REQUIRE(bravo.has_value());
    REQUIRE(center.groups().assign(*alpha, std::array<std::size_t, 2>{0, 1}, 8));
    REQUIRE(center.groups().assign(*bravo, std::array<std::size_t, 2>{4, 5}, 8));

    drone::CommandRequest first{drone::CommandType::move_to, {}, {40, 40, 8, 0}};
    first.target = {drone::CommandTargetKind::group, *alpha, 0};
    drone::CommandRequest second{drone::CommandType::move_to, {}, {10, 10, 8, 0}};
    second.target = {drone::CommandTargetKind::group, *bravo, 0};

    const auto a = center.issue(first, {}, 8, 0.0);
    const auto b = center.issue(second, {}, 8, 0.0);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());

    center.tick(sim, 0.0);

    std::size_t executing = 0;
    for (const auto& record : center.history()) {
        if (record.status == drone::CommandStatus::executing) ++executing;
    }
    REQUIRE(executing == 2U);
}

TEST_CASE("A1 overlapping targets serialise in issue order", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu_parallel,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    const auto first = center.issue(move, {}, 8, 0.0);
    const auto second = center.issue(move, {}, 8, 0.0);
    REQUIRE(first.has_value());
    REQUIRE(second.has_value());

    center.tick(sim, 0.0);

    for (const auto& record : center.history()) {
        if (record.id == *first) {
            REQUIRE(record.status == drone::CommandStatus::executing);
        }
        if (record.id == *second) {
            REQUIRE(record.status == drone::CommandStatus::queued);
        }
    }
}
