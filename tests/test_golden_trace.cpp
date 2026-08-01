#include "support/golden_trace.hpp"

#include "core/state.hpp"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <string>

#include <catch2/catch_test_macros.hpp>

TEST_CASE("C++ loader reads a Python golden trace", "[parity][phase0]") {
    const auto manifest = std::filesystem::path(DRONE_TEST_DATA_DIR) /
        "takeoff_hover_n25_seed42.json";
    const auto trace = drone::test::GoldenTrace::load(manifest);

    REQUIRE(trace.scenario() == "takeoff_hover");
    REQUIRE(trace.seed() == 42);
    REQUIRE(trace.drone_count() == 25);
    REQUIRE(trace.tick_count() >= 1);
    REQUIRE(trace.stride() == 13);
    REQUIRE(trace.control_dt() == 0.02F);
    REQUIRE(trace.physics_dt() == 0.004F);

    const auto has_field = [&](const std::string& name) {
        return std::ranges::any_of(trace.fields(), [&](const auto& field) {
            return field.name == name;
        });
    };
    REQUIRE(has_field("position"));
    REQUIRE(has_field("velocity"));
    REQUIRE(has_field("target"));
    REQUIRE(has_field("battery"));
    REQUIRE(has_field("health"));
    REQUIRE(has_field("armed"));
    REQUIRE(has_field("crashed"));

    const auto first = trace.drone(0, 0);
    REQUIRE(first.size() == trace.stride());
    REQUIRE(first[11] == 1.0F);
    REQUIRE(first[12] == 0.0F);
}

TEST_CASE("SoA state buffers are 32-byte aligned", "[core][phase0]") {
    drone::SwarmState state;
    state.resize(25);

    const auto is_aligned = [](const auto& values) {
        return reinterpret_cast<std::uintptr_t>(values.data()) % 32U == 0U;
    };
    REQUIRE(is_aligned(state.x));
    REQUIRE(is_aligned(state.y));
    REQUIRE(is_aligned(state.z));
    REQUIRE(is_aligned(state.vx));
    REQUIRE(is_aligned(state.vy));
    REQUIRE(is_aligned(state.vz));
    REQUIRE(is_aligned(state.roll));
    REQUIRE(is_aligned(state.pitch));
    REQUIRE(is_aligned(state.yaw));
    REQUIRE(is_aligned(state.motor_0));
    REQUIRE(is_aligned(state.motor_1));
    REQUIRE(is_aligned(state.motor_2));
    REQUIRE(is_aligned(state.motor_3));
    REQUIRE(is_aligned(state.target_x));
    REQUIRE(is_aligned(state.target_y));
    REQUIRE(is_aligned(state.target_z));
    REQUIRE(is_aligned(state.battery));
    REQUIRE(is_aligned(state.health));
    REQUIRE(is_aligned(state.armed));
    REQUIRE(is_aligned(state.crashed));
}
