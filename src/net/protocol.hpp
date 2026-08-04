#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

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

enum class EnvelopeType { meta, state, obstacles, unknown };

// Decodes exactly what ProtocolEncoder emits. Hand-rolled rather than DOM-based
// because a 10,000-drone state envelope is ~1.56 MB and a replay fixture is
// hundreds of megabytes; a DOM per line is unaffordable. Order-tolerant on keys.
class ProtocolDecoder {
public:
    [[nodiscard]] static EnvelopeType peek(std::string_view line) noexcept;
    [[nodiscard]] static bool meta(std::string_view line, Meta& out);
    [[nodiscard]] static bool state(std::string_view line, double& time, SwarmState& out);
    [[nodiscard]] static bool obstacles(
        std::string_view line, double& time, std::vector<Obstacle>& out
    );
};

}  // namespace drone::net
