#include "net/protocol.hpp"

#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace drone::net {
namespace {

void append_literal(std::string& target, std::string_view value) {
    target.append(value.data(), value.size());
}

}  // namespace

ProtocolEncoder::ProtocolEncoder(std::size_t drone_capacity) {
    buffer_.reserve(256 + drone_capacity * 260);
}

void ProtocolEncoder::number(double value) {
    if (!std::isfinite(value)) value = 0.0;
    char chars[64];
    const auto result = std::to_chars(
        chars, chars + sizeof(chars), value, std::chars_format::general,
        std::numeric_limits<double>::max_digits10
    );
    if (result.ec != std::errc{}) throw std::runtime_error("JSON number conversion failed");
    buffer_.append(chars, result.ptr);
}

void ProtocolEncoder::integer(std::size_t value) {
    char chars[32];
    const auto result = std::to_chars(chars, chars + sizeof(chars), value);
    buffer_.append(chars, result.ptr);
}

void ProtocolEncoder::string(std::string_view value) {
    buffer_.push_back('"');
    constexpr char hex[] = "0123456789abcdef";
    for (const unsigned char ch : value) {
        switch (ch) {
        case '"': append_literal(buffer_, "\\\""); break;
        case '\\': append_literal(buffer_, "\\\\"); break;
        case '\b': append_literal(buffer_, "\\b"); break;
        case '\f': append_literal(buffer_, "\\f"); break;
        case '\n': append_literal(buffer_, "\\n"); break;
        case '\r': append_literal(buffer_, "\\r"); break;
        case '\t': append_literal(buffer_, "\\t"); break;
        default:
            if (ch < 0x20U) {
                append_literal(buffer_, "\\u00");
                buffer_.push_back(hex[ch >> 4U]);
                buffer_.push_back(hex[ch & 0x0FU]);
            } else {
                buffer_.push_back(static_cast<char>(ch));
            }
        }
    }
    buffer_.push_back('"');
}

void ProtocolEncoder::vec3(float x, float y, float z) {
    buffer_.push_back('['); number(x); buffer_.push_back(',');
    number(y); buffer_.push_back(','); number(z); buffer_.push_back(']');
}

const std::string& ProtocolEncoder::meta(const Meta& value) {
    buffer_.clear();
    append_literal(buffer_, "{\"type\":\"meta\",\"protocol_version\":1,\"start_time\":");
    number(value.start_time);
    append_literal(buffer_, ",\"scenario\":");
    if (value.scenario) string(*value.scenario); else append_literal(buffer_, "null");
    append_literal(buffer_, ",\"sim_dt\":"); number(value.sim_dt);
    append_literal(buffer_, ",\"n\":"); integer(value.n); buffer_.push_back('}');
    return buffer_;
}

const std::string& ProtocolEncoder::state(double time, const SwarmState& value) {
    const std::size_t count = value.size();
    buffer_.clear();
    append_literal(buffer_, "{\"type\":\"state\",\"t\":"); number(time);
    append_literal(buffer_, ",\"n\":"); integer(count);
    const auto vectors = [this, count](std::string_view name, const auto& x,
                                      const auto& y, const auto& z) {
        append_literal(buffer_, ",\""); append_literal(buffer_, name);
        append_literal(buffer_, "\":[");
        for (std::size_t i = 0; i < count; ++i) {
            if (i) buffer_.push_back(',');
            vec3(x[i], y[i], z[i]);
        }
        buffer_.push_back(']');
    };
    vectors("pos", value.x, value.y, value.z);
    vectors("vel", value.vx, value.vy, value.vz);
    vectors("ori", value.roll, value.pitch, value.yaw);
    const auto booleans = [this, count](std::string_view name, const auto& values) {
        append_literal(buffer_, ",\""); append_literal(buffer_, name);
        append_literal(buffer_, "\":[");
        for (std::size_t i = 0; i < count; ++i) {
            if (i) buffer_.push_back(',');
            append_literal(buffer_, values[i] != 0U ? "true" : "false");
        }
        buffer_.push_back(']');
    };
    booleans("armed", value.armed);
    booleans("crashed", value.crashed);
    const auto scalars = [this, count](std::string_view name, const auto& values) {
        append_literal(buffer_, ",\""); append_literal(buffer_, name);
        append_literal(buffer_, "\":[");
        for (std::size_t i = 0; i < count; ++i) {
            if (i) buffer_.push_back(',');
            number(values[i]);
        }
        buffer_.push_back(']');
    };
    scalars("battery", value.battery);
    scalars("health", value.health);
    vectors("targets", value.target_x, value.target_y, value.target_z);
    buffer_.push_back('}');
    return buffer_;
}

const std::string& ProtocolEncoder::obstacles(
    double time, std::span<const Obstacle> value
) {
    buffer_.clear();
    append_literal(buffer_, "{\"type\":\"obstacles\",\"t\":"); number(time);
    append_literal(buffer_, ",\"n\":"); integer(value.size());
    append_literal(buffer_, ",\"obstacles\":[");
    for (std::size_t i = 0; i < value.size(); ++i) {
        if (i) buffer_.push_back(',');
        const auto& obstacle = value[i];
        append_literal(buffer_, "{\"id\":");
        if (obstacle.stable_id.empty()) string("obs-unknown-" + std::to_string(i));
        else string(obstacle.stable_id);
        append_literal(buffer_, ",\"type\":");
        const char* type = obstacle.type == ObstacleType::sphere ? "sphere" :
            obstacle.type == ObstacleType::cylinder ? "cylinder" : "box";
        string(type);
        append_literal(buffer_, ",\"pos\":");
        vec3(obstacle.center.x, obstacle.center.y, obstacle.center.z);
        if (obstacle.type == ObstacleType::sphere) {
            append_literal(buffer_, ",\"radius\":"); number(obstacle.radius);
        } else if (obstacle.type == ObstacleType::cylinder) {
            append_literal(buffer_, ",\"radius\":"); number(obstacle.radius);
            append_literal(buffer_, ",\"height\":"); number(obstacle.half_height * 2.0F);
        } else {
            append_literal(buffer_, ",\"half_extents\":");
            vec3(obstacle.extents.x, obstacle.extents.y, obstacle.extents.z);
        }
        if (!obstacle.subtype.empty()) {
            append_literal(buffer_, ",\"subtype\":"); string(obstacle.subtype);
        }
        if (obstacle.variant >= 0) {
            append_literal(buffer_, ",\"variant\":"); integer(static_cast<std::size_t>(obstacle.variant));
        }
        buffer_.push_back('}');
    }
    append_literal(buffer_, "]}");
    return buffer_;
}

}  // namespace drone::net
