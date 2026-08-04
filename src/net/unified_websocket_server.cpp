#include "net/unified_websocket_server.hpp"

#include "net/protocol.hpp"

#include <ixwebsocket/IXNetSystem.h>
#include <ixwebsocket/IXWebSocketMessage.h>
#include <ixwebsocket/IXWebSocketServer.h>

#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace drone::net {

struct UnifiedWebSocketServer::Impl {
    Impl(std::string host_value, std::uint16_t port_value, double dt, std::size_t count)
        : host(std::move(host_value)), port(port_value), encoder(count) {
        metadata.sim_dt = dt;
        metadata.n = 0;
        metadata.start_time = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
    }

    void notify_taps(std::string_view line) noexcept {
        std::vector<Tap> copy;
        {
            std::lock_guard lock(mutex);
            copy = taps;
        }
        for (auto& tap : copy) {
            try { tap(line); } catch (...) {}
        }
    }

    void send_all(const std::string& line) {
        if (!server) return;
        for (const auto& client : server->getClients()) {
            client->sendUtf8Text(line);
        }
    }

    std::string host;
    std::uint16_t port;
    ProtocolEncoder encoder;
    Meta metadata;
    std::unique_ptr<ix::WebSocketServer> server;
    std::mutex mutex;
    std::vector<Tap> taps;
    std::string latest_state;
    std::string latest_obstacles;
    std::uint64_t obstacle_generation = (std::numeric_limits<std::uint64_t>::max)();
    std::chrono::steady_clock::time_point last_state{};
    bool network_initialized = false;
};

UnifiedWebSocketServer::UnifiedWebSocketServer(
    std::string host, std::uint16_t port, double sim_dt, std::size_t count
) : impl_(std::make_unique<Impl>(std::move(host), port, sim_dt, count)) {}

UnifiedWebSocketServer::~UnifiedWebSocketServer() { stop(); }

void UnifiedWebSocketServer::set_scenario(std::string scenario) {
    std::lock_guard lock(impl_->mutex);
    if (scenario.empty() || scenario == "none") impl_->metadata.scenario.reset();
    else impl_->metadata.scenario = std::move(scenario);
}

void UnifiedWebSocketServer::add_tap(Tap tap) {
    Tap callback = tap;
    {
        std::lock_guard lock(impl_->mutex);
        impl_->taps.push_back(std::move(tap));
    }
    ProtocolEncoder encoder;
    const std::string meta = encoder.meta(impl_->metadata);
    try { callback(meta); } catch (...) {}
}

void UnifiedWebSocketServer::start() {
    if (impl_->server) return;
    ix::initNetSystem();
    impl_->network_initialized = true;
    auto server = std::make_unique<ix::WebSocketServer>(impl_->port, impl_->host);
    server->disablePerMessageDeflate();
    server->setOnClientMessageCallback([this](
        std::shared_ptr<ix::ConnectionState>, ix::WebSocket& socket,
        const ix::WebSocketMessagePtr& message
    ) {
        if (message->type != ix::WebSocketMessageType::Open) return;
        std::string meta;
        std::string obstacles;
        std::string state;
        {
            std::lock_guard lock(impl_->mutex);
            ProtocolEncoder encoder;
            meta = encoder.meta(impl_->metadata);
            obstacles = impl_->latest_obstacles;
            state = impl_->latest_state;
        }
        socket.sendUtf8Text(meta);
        if (!obstacles.empty()) socket.sendUtf8Text(obstacles);
        if (!state.empty()) socket.sendUtf8Text(state);
    });
    const auto result = server->listen();
    if (!result.first) {
        ix::uninitNetSystem();
        impl_->network_initialized = false;
        throw std::runtime_error("WebSocket listen failed: " + result.second);
    }
    server->start();
    impl_->server = std::move(server);
}

void UnifiedWebSocketServer::stop() noexcept {
    if (impl_->server) {
        impl_->server->stop();
        impl_->server.reset();
    }
    if (impl_->network_initialized) {
        ix::uninitNetSystem();
        impl_->network_initialized = false;
    }
}

bool UnifiedWebSocketServer::broadcast_state(
    const SwarmState& state, double sim_time
) {
    constexpr auto interval = std::chrono::duration<double>(1.0 / 30.0);
    const auto now = std::chrono::steady_clock::now();
    if (impl_->last_state.time_since_epoch().count() != 0 &&
        now - impl_->last_state < interval) return false;
    impl_->last_state = now;
    std::string line = impl_->encoder.state(sim_time, state);
    {
        std::lock_guard lock(impl_->mutex);
        impl_->metadata.n = state.size();
        impl_->latest_state = line;
    }
    impl_->notify_taps(line);
    impl_->send_all(line);
    return true;
}

bool UnifiedWebSocketServer::set_obstacles(
    std::span<const Obstacle> obstacles, std::uint64_t generation,
    double timestamp
) {
    std::string line = impl_->encoder.obstacles(timestamp, obstacles);
    impl_->notify_taps(line);
    {
        std::lock_guard lock(impl_->mutex);
        impl_->latest_obstacles = line;
        if (impl_->obstacle_generation == generation) return false;
        impl_->obstacle_generation = generation;
    }
    impl_->send_all(line);
    return true;
}

}  // namespace drone::net
