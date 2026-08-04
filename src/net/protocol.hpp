#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "core/state.hpp"
#include "sim/obstacles.hpp"

namespace drone::net {

inline constexpr int protocol_version = 1;
inline constexpr unsigned short default_port = 8767;

struct Meta {
    double start_time = 0.0;
    std::optional<std::string> scenario;
    double sim_dt = 0.004;
    std::size_t n = 0;
};

class ProtocolEncoder {
public:
    explicit ProtocolEncoder(std::size_t drone_capacity = 0);

    [[nodiscard]] const std::string& meta(const Meta& value);
    [[nodiscard]] const std::string& state(double time, const SwarmState& value);
    [[nodiscard]] const std::string& obstacles(
        double time, std::span<const Obstacle> value
    );

private:
    void number(double value);
    void integer(std::size_t value);
    void string(std::string_view value);
    void vec3(float x, float y, float z);

    std::string buffer_;
};

}  // namespace drone::net
