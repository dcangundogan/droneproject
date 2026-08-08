#include "render/selection_marker.hpp"
#include "render/selection_state.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

TEST_CASE("R7 selection markers are an independent compact stream", "[r7][selection]") {
    constexpr std::array<float, 4> x{1.0F, 2.0F, 3.0F, 4.0F};
    constexpr std::array<float, 4> y{5.0F, 6.0F, 7.0F, 8.0F};
    constexpr std::array<float, 4> z{9.0F, 10.0F, 11.0F, 12.0F};
    constexpr std::array<unsigned char, 4> flags{};
    const drone::render::FrameView frame{
        0.0, x.size(), x.data(), y.data(), z.data(), x.data(),
        flags.data(), flags.data()};
    drone::render::SelectionState selection;
    selection.add(3);
    selection.add(1);
    std::array<drone::render::Instance, 4> markers{};

    const auto count = drone::render::pack_selection_markers(
        selection, frame, markers);
    REQUIRE(count == 2);
    REQUIRE(markers[0].pos[0] == 2.0F);
    REQUIRE(markers[1].pos[0] == 4.0F);
    REQUIRE(markers[0].rgba == drone::render::selection_marker_color);
    REQUIRE(x[1] == 2.0F);  // Source simulation view is untouched.
}

TEST_CASE("R7 marker packing allocates nothing per frame", "[r7][allocation]") {
    constexpr std::array<float, 2> position{1.0F, 2.0F};
    constexpr std::array<unsigned char, 2> flags{};
    const drone::render::FrameView frame{
        0.0, 2, position.data(), position.data(), position.data(),
        position.data(), flags.data(), flags.data()};
    drone::render::SelectionState selection;
    selection.add(0);
    selection.add(1);
    std::array<drone::render::Instance, 2> markers{};

    drone::test::begin_allocation_probe();
    const auto count = drone::render::pack_selection_markers(
        selection, frame, markers);
    const auto allocations = drone::test::end_allocation_probe();
    REQUIRE(count == 2);
    REQUIRE(allocations == 0);
}

TEST_CASE("R7 selection revision tracks marker membership changes", "[r7][selection]") {
    drone::render::SelectionState selection;
    const auto empty_revision = selection.revision();
    selection.add(4);
    REQUIRE(selection.revision() == empty_revision + 1);

    const auto selected_revision = selection.revision();
    selection.add(4);
    REQUIRE(selection.revision() == selected_revision);
    selection.select_only(4);
    REQUIRE(selection.revision() == selected_revision);

    selection.remove(4);
    REQUIRE(selection.revision() == selected_revision + 1);
}
