#include "core/backend.hpp"

#include <cstdlib>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace {

void set_backend_environment(const char* value) {
#ifdef _WIN32
    REQUIRE(_putenv_s("DRONE_BACKEND", value) == 0);
#else
    REQUIRE(setenv("DRONE_BACKEND", value, 1) == 0);
#endif
}

void clear_backend_environment() {
#ifdef _WIN32
    REQUIRE(_putenv_s("DRONE_BACKEND", "") == 0);
#else
    REQUIRE(unsetenv("DRONE_BACKEND") == 0);
#endif
}

}  // namespace

TEST_CASE("backend selection uses native crossover and preserves overrides", "[backend][phase5]") {
    clear_backend_environment();
    REQUIRE(drone::pick_backend(100, true) == drone::BackendKind::cpu_parallel);
    REQUIRE(drone::pick_backend(1249, true) == drone::BackendKind::cpu_parallel);
    REQUIRE(drone::pick_backend(1250, true) == drone::BackendKind::cuda);
    REQUIRE(drone::pick_backend(1000, false) == drone::BackendKind::cpu_parallel);

    set_backend_environment("  GPU ");
    REQUIRE(drone::pick_backend(25, false) == drone::BackendKind::cuda);
    set_backend_environment("cpu_par");
    REQUIRE(drone::pick_backend(2000, true) == drone::BackendKind::cpu_parallel);
    clear_backend_environment();
}
