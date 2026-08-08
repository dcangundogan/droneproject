#include "render/selection_state.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

TEST_CASE("selection has one shared multi-select representation", "[r6][selection]") {
    drone::render::SelectionState selection;
    selection.add(9);
    selection.add(2);
    selection.add(9);

    REQUIRE(selection.indices().size() == 2);
    REQUIRE(selection.indices()[0] == 2);
    REQUIRE(selection.indices()[1] == 9);
    REQUIRE(selection.primary() == 9);

    selection.toggle(2);
    REQUIRE_FALSE(selection.contains(2));
    selection.select_only(4);
    REQUIRE(selection.indices().size() == 1);
    REQUIRE(selection.primary() == 4);

    const std::array<std::size_t, 5> group{7, 1, 7, 3, 1};
    selection.set(group);
    REQUIRE(selection.indices().size() == 3);
    REQUIRE(selection.indices()[0] == 1);
    REQUIRE(selection.indices()[1] == 3);
    REQUIRE(selection.indices()[2] == 7);
}

TEST_CASE("selection navigation clamps and trims", "[r6][selection]") {
    drone::render::SelectionState selection;
    REQUIRE(selection.move_primary(1, 10));
    REQUIRE(selection.primary() == 1);
    REQUIRE(selection.move_primary(100, 10));
    REQUIRE(selection.primary() == 9);
    REQUIRE(selection.move_primary(-100, 10));
    REQUIRE(selection.primary() == 0);
    selection.add(8);
    selection.trim(5);
    REQUIRE_FALSE(selection.contains(8));
    selection.trim(0);
    REQUIRE(selection.empty());
}

TEST_CASE("reserved single-selection updates allocate nothing", "[r6][allocation]") {
    drone::render::SelectionState selection;
    selection.select_only(0);

    drone::test::begin_allocation_probe();
    for (std::size_t index = 0; index < 1000; ++index) {
        selection.select_only(index);
        selection.move_primary(1, 10000);
    }
    const auto allocations = drone::test::end_allocation_probe();

    REQUIRE(allocations == 0);
}
