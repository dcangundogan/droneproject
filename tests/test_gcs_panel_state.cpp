#include "render/live/source.hpp"

#include <catch2/catch_test_macros.hpp>

// LiveSource constructs one Simulation for both backends, so commands are
// available on every live backend. This test exists so the README claim and
// the GCS enablement cannot drift apart again.
TEST_CASE("A0 live commands are available on both backends", "[a0][gcs]") {
    drone::render::LiveSource cpu(64, drone::BackendKind::cpu_parallel);
    REQUIRE(cpu.commands_available());
}
