#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "core/state.hpp"
#include "sim/obstacles.hpp"

namespace drone::net {

class UnifiedWebSocketServer {
public:
    using Tap = std::function<void(std::string_view)>;

    UnifiedWebSocketServer(
        std::string host = "127.0.0.1", std::uint16_t port = 8767,
        double sim_dt = 0.004, std::size_t count = 0
    );
    ~UnifiedWebSocketServer();
    UnifiedWebSocketServer(const UnifiedWebSocketServer&) = delete;
    UnifiedWebSocketServer& operator=(const UnifiedWebSocketServer&) = delete;

    void set_scenario(std::string scenario);
    void add_tap(Tap tap);
    void start();
    void stop() noexcept;
    bool broadcast_state(const SwarmState& state, double sim_time);
    bool set_obstacles(
        std::span<const Obstacle> obstacles, std::uint64_t generation,
        double timestamp
    );

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::net
