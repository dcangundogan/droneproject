#include "net/unified_websocket_server.hpp"

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <catch2/catch_test_macros.hpp>

TEST_CASE("server taps start with meta and state is capped at 30 Hz", "[phase6][network]") {
    drone::net::UnifiedWebSocketServer server("127.0.0.1", 0, 0.004, 1);
    server.set_scenario("showcase");
    std::vector<std::string> lines;
    server.add_tap([&lines](std::string_view line) { lines.emplace_back(line); });
    REQUIRE(lines.size() == 1);
    REQUIRE(lines.front().find("\"type\":\"meta\"") != std::string::npos);
    drone::SwarmState state;
    state.resize(1);
    REQUIRE(server.broadcast_state(state, 0.0));
    REQUIRE_FALSE(server.broadcast_state(state, 0.004));
    REQUIRE(lines.size() == 2);
}

TEST_CASE("obstacle network publication changes only with generation", "[phase6][network]") {
    drone::net::UnifiedWebSocketServer server("127.0.0.1", 0);
    auto obstacle = drone::Obstacle::sphere({}, 1.0F);
    REQUIRE(server.set_obstacles(std::span(&obstacle, 1), 7, 1.0));
    REQUIRE_FALSE(server.set_obstacles(std::span(&obstacle, 1), 7, 2.0));
    REQUIRE(server.set_obstacles(std::span(&obstacle, 1), 8, 3.0));
}
