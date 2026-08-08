#include "render/drone_lod.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

#include <glm/mat4x4.hpp>

TEST_CASE("R2 packer culls and compacts all three drone LODs", "[r2][lod]") {
    constexpr std::array<float, 5> x{{0.0F, 0.5F, -0.9F, 5.0F, 0.0F}};
    constexpr std::array<float, 5> y{{0.0F, 0.0F, 0.0F, 0.0F, 5.0F}};
    constexpr std::array<float, 5> z{{0.0F, 0.0F, 0.0F, 0.0F, 0.0F}};
    constexpr std::array<float, 5> yaw{};
    constexpr std::array<unsigned char, 5> armed{{1, 0, 0, 0, 0}};
    constexpr std::array<unsigned char, 5> crashed{};
    const drone::render::FrameView frame{
        0.0, x.size(), x.data(), y.data(), z.data(), yaw.data(),
        armed.data(), crashed.data()};

    drone::render::DronePacker packer({0.6F, 0.8F, 1, 0.0F});
    packer.reset(frame.count);
    std::array<drone::render::Instance, 5> l0{};
    std::array<drone::render::Instance, 5> l1{};
    std::array<drone::render::Instance, 5> l2{};

    const auto counts = packer.pack(
        frame, glm::mat4{1.0F}, glm::vec3{0.0F}, false, l0, l1, l2);

    REQUIRE(counts.l0 == 1);
    REQUIRE(counts.l1 == 1);  // L0 overflow is demoted, never discarded.
    REQUIRE(counts.l2 == 1);
    REQUIRE(counts.culled == 2);
    REQUIRE(l0[0].pos[0] == 0.0F);  // The nearest candidate wins the L0 cap.
    REQUIRE(l0[0].rgba == drone::render::status_color(true, false));
}

TEST_CASE("realistic R2 packing disables status tint", "[r2][lod]") {
    constexpr std::array<float, 1> position{{0.0F}};
    constexpr std::array<unsigned char, 1> armed{{1}};
    constexpr std::array<unsigned char, 1> crashed{{0}};
    const drone::render::FrameView frame{
        0.0, 1, position.data(), position.data(), position.data(),
        position.data(), armed.data(), crashed.data()};
    drone::render::DronePacker packer({1.0F, 2.0F, 1, 0.0F});
    packer.reset(1);
    std::array<drone::render::Instance, 1> l0{};
    std::array<drone::render::Instance, 1> l1{};
    std::array<drone::render::Instance, 1> l2{};

    const auto counts = packer.pack(
        frame, glm::mat4{1.0F}, glm::vec3{0.0F}, true, l0, l1, l2);

    REQUIRE(counts.l0 == 1);
    REQUIRE(l0[0].rgba == 0xFFFFFFFFu);
}

TEST_CASE("R2 replay pack reuses reset-time storage", "[r2][lod][allocation]") {
    constexpr std::array<float, 4> position{{0.0F, 0.1F, 0.2F, 0.3F}};
    constexpr std::array<unsigned char, 4> flags{};
    const drone::render::FrameView frame{
        0.0, position.size(), position.data(), position.data(), position.data(),
        position.data(), flags.data(), flags.data()};
    drone::render::DronePacker packer({1.0F, 2.0F, 2, 0.0F});
    packer.reset(frame.count);
    std::array<drone::render::Instance, 4> l0{};
    std::array<drone::render::Instance, 4> l1{};
    std::array<drone::render::Instance, 4> l2{};
    static_cast<void>(packer.pack(
        frame, glm::mat4{1.0F}, glm::vec3{0.0F}, false, l0, l1, l2));

    drone::test::begin_allocation_probe();
    static_cast<void>(packer.pack(
        frame, glm::mat4{1.0F}, glm::vec3{0.0F}, false, l0, l1, l2));
    const auto allocations = drone::test::end_allocation_probe();

    REQUIRE(allocations == 0);
}
