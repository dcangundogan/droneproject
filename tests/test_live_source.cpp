#include "render/live/source.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

TEST_CASE("CPU live source advances fixed-step engine without a replay", "[r3][live]") {
    drone::render::LiveSource source(25, drone::BackendKind::cpu_parallel);
    REQUIRE(source.count() == 25);
    REQUIRE(source.backend_label() == "cpu_par");
    REQUIRE_FALSE(source.device_state().has_value());

    source.advance(0.020);
    REQUIRE(source.steps() == 5);
    REQUIRE(source.time() == Catch::Approx(0.020).margin(1.0e-6));
    const auto frame = source.current();
    REQUIRE(frame.count == 25);
    REQUIRE(frame.x != nullptr);
    REQUIRE(source.drone(0).has_value());
    REQUIRE_FALSE(source.obstacles().empty());
}
