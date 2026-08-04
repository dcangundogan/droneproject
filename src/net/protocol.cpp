#include "net/protocol.hpp"

#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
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

namespace {

// Bound on skip_value's recursion depth. A corrupted line with thousands of
// nested brackets under an unknown key must be rejected, not recurse until
// the stack overflows; no legitimate protocol-v1 value nests anywhere close
// to this deep.
constexpr int kMaxSkipDepth = 64;

struct Cursor {
    const char* p;
    const char* end;

    void skip_ws() noexcept {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
    }
    [[nodiscard]] bool eat(char c) noexcept {
        skip_ws();
        if (p < end && *p == c) { ++p; return true; }
        return false;
    }
    [[nodiscard]] bool number(double& out) noexcept {
        skip_ws();
        const auto result = std::from_chars(p, end, out);
        if (result.ec != std::errc{}) return false;
        p = result.ptr;
        return true;
    }
    // Reads a JSON string, undoing the escapes ProtocolEncoder::string emits.
    [[nodiscard]] bool string(std::string& out);
    // Reads a key name and the following ':'.
    [[nodiscard]] bool key(std::string& out);
    // Skips exactly one JSON value of any type (used for unknown keys).
    [[nodiscard]] bool skip_value() noexcept;
};

bool Cursor::string(std::string& out) {
    skip_ws();
    if (p >= end || *p != '"') return false;
    ++p;
    out.clear();
    while (p < end && *p != '"') {
        char ch = *p;
        if (ch == '\\') {
            ++p;
            if (p >= end) return false;
            switch (*p) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                // ProtocolEncoder::string only ever emits \u00XX for control
                // characters below 0x20; that is the only escape we need to
                // reverse.
                if (end - p < 5) return false;
                unsigned int code = 0;
                for (int i = 1; i <= 4; ++i) {
                    const char h = p[i];
                    code <<= 4U;
                    if (h >= '0' && h <= '9') code |= static_cast<unsigned int>(h - '0');
                    else if (h >= 'a' && h <= 'f') code |= static_cast<unsigned int>(h - 'a' + 10);
                    else if (h >= 'A' && h <= 'F') code |= static_cast<unsigned int>(h - 'A' + 10);
                    else return false;
                }
                out.push_back(static_cast<char>(code & 0xFFU));
                p += 4;
                break;
            }
            default: return false;
            }
            ++p;
        } else {
            out.push_back(ch);
            ++p;
        }
    }
    if (p >= end || *p != '"') return false;
    ++p;
    return true;
}

bool Cursor::key(std::string& out) {
    skip_ws();
    if (!string(out)) return false;
    return eat(':');
}

// Recursion-depth-bounded implementation behind Cursor::skip_value. A free
// function (rather than a further member of Cursor) so the depth counter is
// an explicit parameter, not mutable state on the cursor.
[[nodiscard]] bool skip_value_bounded(Cursor& c, int depth) noexcept {
    if (depth > kMaxSkipDepth) return false;
    c.skip_ws();
    if (c.p >= c.end) return false;
    const char ch = *c.p;
    if (ch == '"') {
        ++c.p;
        while (c.p < c.end && *c.p != '"') {
            if (*c.p == '\\') {
                ++c.p;
                if (c.p >= c.end) return false;
            }
            ++c.p;
        }
        if (c.p >= c.end) return false;
        ++c.p;
        return true;
    }
    if (ch == '{' || ch == '[') {
        const char close = (ch == '{') ? '}' : ']';
        ++c.p;
        c.skip_ws();
        if (c.p < c.end && *c.p == close) { ++c.p; return true; }
        while (true) {
            if (ch == '{') {
                c.skip_ws();
                if (c.p >= c.end || *c.p != '"') return false;
                if (!skip_value_bounded(c, depth + 1)) return false;  // the key string itself
                if (!c.eat(':')) return false;
                if (!skip_value_bounded(c, depth + 1)) return false;
            } else {
                if (!skip_value_bounded(c, depth + 1)) return false;
            }
            c.skip_ws();
            if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
            if (c.p < c.end && *c.p == close) { ++c.p; return true; }
            return false;
        }
    }
    if (ch == 't') {
        if (c.end - c.p >= 4 && std::strncmp(c.p, "true", 4) == 0) { c.p += 4; return true; }
        return false;
    }
    if (ch == 'f') {
        if (c.end - c.p >= 5 && std::strncmp(c.p, "false", 5) == 0) { c.p += 5; return true; }
        return false;
    }
    if (ch == 'n') {
        if (c.end - c.p >= 4 && std::strncmp(c.p, "null", 4) == 0) { c.p += 4; return true; }
        return false;
    }
    double tmp = 0.0;
    return c.number(tmp);
}

bool Cursor::skip_value() noexcept { return skip_value_bounded(*this, 0); }

// Reads `[a,b,c]` into three floats.
[[nodiscard]] bool read_vec3(Cursor& c, float& x, float& y, float& z) {
    if (!c.eat('[')) return false;
    double dx = 0.0;
    double dy = 0.0;
    double dz = 0.0;
    if (!c.number(dx)) return false;
    if (!c.eat(',')) return false;
    if (!c.number(dy)) return false;
    if (!c.eat(',')) return false;
    if (!c.number(dz)) return false;
    if (!c.eat(']')) return false;
    x = static_cast<float>(dx);
    y = static_cast<float>(dy);
    z = static_cast<float>(dz);
    return true;
}

// Reads `[[a,b,c],...]` of exactly `count` triples into three SoA buffers.
[[nodiscard]] bool read_vec3_array(
    Cursor& c, std::size_t count,
    StateBuffer<float>& x, StateBuffer<float>& y, StateBuffer<float>& z
) {
    if (!c.eat('[')) return false;
    if (count == 0) return c.eat(']');
    for (std::size_t i = 0; i < count; ++i) {
        if (i != 0 && !c.eat(',')) return false;
        float vx = 0.0F;
        float vy = 0.0F;
        float vz = 0.0F;
        if (!read_vec3(c, vx, vy, vz)) return false;
        x[i] = vx;
        y[i] = vy;
        z[i] = vz;
    }
    return c.eat(']');
}

// Reads `[n,n,...]` of exactly `count` numbers.
[[nodiscard]] bool read_scalar_array(
    Cursor& c, std::size_t count, StateBuffer<float>& out
) {
    if (!c.eat('[')) return false;
    if (count == 0) return c.eat(']');
    for (std::size_t i = 0; i < count; ++i) {
        if (i != 0 && !c.eat(',')) return false;
        double value = 0.0;
        if (!c.number(value)) return false;
        out[i] = static_cast<float>(value);
    }
    return c.eat(']');
}

// Reads `[true,false,...]` of exactly `count` literals.
[[nodiscard]] bool read_bool_array(
    Cursor& c, std::size_t count, StateBuffer<unsigned char>& out
) {
    if (!c.eat('[')) return false;
    if (count == 0) return c.eat(']');
    for (std::size_t i = 0; i < count; ++i) {
        if (i != 0 && !c.eat(',')) return false;
        c.skip_ws();
        if (c.end - c.p >= 4 && std::strncmp(c.p, "true", 4) == 0) {
            out[i] = 1U;
            c.p += 4;
        } else if (c.end - c.p >= 5 && std::strncmp(c.p, "false", 5) == 0) {
            out[i] = 0U;
            c.p += 5;
        } else {
            return false;
        }
    }
    return c.eat(']');
}

// Parses a JSON number that must be non-negative (rejecting negative values
// and, via the negated `>=`, NaN -- std::from_chars accepts the bare word
// "nan", and NaN compares false against every ordinary relational operator,
// so a naive `nd < 0.0` check alone would let it through). Shared by
// read_count and read_swarm_size below, which differ only in how they bound
// the upper end.
[[nodiscard]] bool read_nonnegative_number(Cursor& c, double& out) noexcept {
    double nd = 0.0;
    if (!c.number(nd)) return false;
    if (!(nd >= 0.0)) return false;
    out = nd;
    return true;
}

// Reads a JSON number meant to be an element count for an array that is
// physically present later in the same line (state's "n" against its
// pos/vel/... arrays, obstacles' "n" against its "obstacles" array) and
// bounds it before it is ever cast to std::size_t or used to size an
// allocation. `nd > max_count` rejects both values that overflow the
// std::size_t cast outright (e.g. 1e300 -- UB per [conv.fpint] if cast
// unchecked) and values that fit but could never be backed by this many
// bytes of JSON (e.g. "n":99999999999 on a short line), which would
// otherwise reach SwarmState::resize/AlignedAllocator::allocate and throw
// std::bad_array_new_length or std::bad_alloc instead of returning false. No
// envelope can encode more than one element per byte of `line`, so
// `line.size()` is a safe, cheap upper bound that needs no arbitrary cap.
// `max_count` here is always small enough (a line length) that
// static_cast<double>(max_count) is exact, so this comparison has no
// rounding hazard. NOT for Meta::n -- see read_swarm_size below.
[[nodiscard]] bool read_count(Cursor& c, std::size_t max_count, std::size_t& out) noexcept {
    double nd = 0.0;
    if (!read_nonnegative_number(c, nd)) return false;
    if (nd > static_cast<double>(max_count)) return false;
    out = static_cast<std::size_t>(nd);
    return true;
}

// Reads Meta::n. Unlike state's/obstacles' "n", the meta envelope carries no
// per-element payload at all -- Meta::n just mirrors the swarm's drone count
// for later lines (see unified_websocket_server.cpp) and ProtocolDecoder::meta
// never resizes anything from it. It must therefore NOT be bounded by
// line.size() (a meta line for a 10,000-drone swarm is ~100 bytes). Bound
// only by what std::size_t can represent.
//
// This must NOT be written as `nd > static_cast<double>(SIZE_MAX)`: on a
// 64-bit std::size_t that cast itself rounds *up* to exactly 2^64 (the ULP
// at this magnitude is 2048, and SIZE_MAX is nearer 2^64 than 2^64 - 2048),
// so nd == 2^64 would wrongly pass the guard and reach the
// static_cast<std::size_t> below -- UB per [conv.fpint], since 2^64 is one
// past the largest representable std::size_t. 0x1p64 (== 2^64) is exact in
// IEEE-754 double, so comparing strictly against it has no rounding hazard.
[[nodiscard]] bool read_swarm_size(Cursor& c, std::size_t& out) noexcept {
    double nd = 0.0;
    if (!read_nonnegative_number(c, nd)) return false;
    if (nd >= 0x1p64) return false;
    out = static_cast<std::size_t>(nd);
    return true;
}

// Reads a single obstacle object; used inside ProtocolDecoder::obstacles.
[[nodiscard]] bool read_obstacle(Cursor& c, Obstacle& out) {
    if (!c.eat('{')) return false;

    bool has_type = false;
    ObstacleType type = ObstacleType::sphere;
    bool has_pos = false;
    float px = 0.0F;
    float py = 0.0F;
    float pz = 0.0F;
    bool has_radius = false;
    double radius = 0.0;
    bool has_height = false;
    double height = 0.0;
    bool has_half_extents = false;
    float ex = 0.0F;
    float ey = 0.0F;
    float ez = 0.0F;
    std::string id;
    std::string subtype;
    int variant = -1;

    while (true) {
        std::string field;
        if (!c.key(field)) return false;
        if (field == "id") {
            if (!c.string(id)) return false;
        } else if (field == "type") {
            std::string type_str;
            if (!c.string(type_str)) return false;
            if (type_str == "sphere") type = ObstacleType::sphere;
            else if (type_str == "cylinder") type = ObstacleType::cylinder;
            else if (type_str == "box") type = ObstacleType::box;
            else return false;
            has_type = true;
        } else if (field == "pos") {
            if (!read_vec3(c, px, py, pz)) return false;
            has_pos = true;
        } else if (field == "radius") {
            if (!c.number(radius)) return false;
            has_radius = true;
        } else if (field == "height") {
            if (!c.number(height)) return false;
            has_height = true;
        } else if (field == "half_extents") {
            if (!read_vec3(c, ex, ey, ez)) return false;
            has_half_extents = true;
        } else if (field == "subtype") {
            if (!c.string(subtype)) return false;
        } else if (field == "variant") {
            double value = 0.0;
            if (!c.number(value)) return false;
            // NaN-safe range check: std::from_chars accepts the bare word
            // "nan", and NaN compares false against both < and > so a
            // naive `value < min || value > max` guard lets it through to
            // an out-of-int-range UB cast ([conv.fpint]). Express the safe
            // range positively and negate, the same idiom read_count uses.
            if (!(value >= static_cast<double>(std::numeric_limits<int>::min()) &&
                  value <= static_cast<double>(std::numeric_limits<int>::max()))) {
                return false;
            }
            variant = static_cast<int>(value);
        } else if (!c.skip_value()) {
            return false;
        }

        c.skip_ws();
        if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
        if (c.p < c.end && *c.p == '}') { ++c.p; break; }
        return false;
    }

    if (!has_type || !has_pos) return false;
    if (type == ObstacleType::sphere && !has_radius) return false;
    if (type == ObstacleType::cylinder && (!has_radius || !has_height)) return false;
    if (type == ObstacleType::box && !has_half_extents) return false;

    Obstacle result;
    result.type = type;
    result.center = Vec3{px, py, pz};
    result.stable_id = std::move(id);
    result.subtype = std::move(subtype);
    result.variant = variant;
    if (type == ObstacleType::sphere) {
        result.radius = static_cast<float>(radius);
    } else if (type == ObstacleType::cylinder) {
        result.radius = static_cast<float>(radius);
        // The encoder emits height = half_height * 2 (see obstacles() above).
        result.half_height = static_cast<float>(height) * 0.5F;
    } else {
        result.extents = Vec3{ex, ey, ez};
    }
    out = std::move(result);
    return true;
}

}  // namespace

EnvelopeType ProtocolDecoder::peek(std::string_view line) noexcept {
    Cursor c{line.data(), line.data() + line.size()};
    if (!c.eat('{')) return EnvelopeType::unknown;

    while (true) {
        std::string field;
        if (!c.key(field)) return EnvelopeType::unknown;
        if (field == "type") {
            std::string value;
            if (!c.string(value)) return EnvelopeType::unknown;
            if (value == "meta") return EnvelopeType::meta;
            if (value == "state") return EnvelopeType::state;
            if (value == "obstacles") return EnvelopeType::obstacles;
            return EnvelopeType::unknown;
        }
        if (!c.skip_value()) return EnvelopeType::unknown;

        c.skip_ws();
        if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
        return EnvelopeType::unknown;
    }
}

bool ProtocolDecoder::meta(std::string_view line, Meta& out) {
    Cursor c{line.data(), line.data() + line.size()};
    if (!c.eat('{')) return false;

    bool has_type = false;
    bool type_is_meta = false;
    bool has_start_time = false;
    bool has_scenario = false;
    bool has_sim_dt = false;
    bool has_n = false;
    double start_time = 0.0;
    std::optional<std::string> scenario;
    double sim_dt = 0.0;
    std::size_t n = 0;

    while (true) {
        std::string field;
        if (!c.key(field)) return false;
        if (field == "type") {
            std::string value;
            if (!c.string(value)) return false;
            type_is_meta = (value == "meta");
            has_type = true;
            if (!type_is_meta) return false;
        } else if (field == "start_time") {
            if (!c.number(start_time)) return false;
            has_start_time = true;
        } else if (field == "scenario") {
            c.skip_ws();
            if (c.p < c.end && *c.p == 'n') {
                if (c.end - c.p >= 4 && std::strncmp(c.p, "null", 4) == 0) {
                    c.p += 4;
                    scenario.reset();
                } else {
                    return false;
                }
            } else {
                std::string value;
                if (!c.string(value)) return false;
                scenario = std::move(value);
            }
            has_scenario = true;
        } else if (field == "sim_dt") {
            if (!c.number(sim_dt)) return false;
            has_sim_dt = true;
        } else if (field == "n") {
            if (!read_swarm_size(c, n)) return false;
            has_n = true;
        } else if (!c.skip_value()) {
            return false;
        }

        c.skip_ws();
        if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
        if (c.p < c.end && *c.p == '}') { ++c.p; break; }
        return false;
    }

    if (!has_type || !type_is_meta || !has_start_time || !has_scenario ||
        !has_sim_dt || !has_n) {
        return false;
    }

    out.start_time = start_time;
    out.scenario = std::move(scenario);
    out.sim_dt = sim_dt;
    out.n = n;
    return true;
}

bool ProtocolDecoder::state(std::string_view line, double& time, SwarmState& out) {
    Cursor c{line.data(), line.data() + line.size()};
    if (!c.eat('{')) return false;

    bool has_type = false;
    bool type_is_state = false;
    bool has_t = false;
    bool has_n = false;
    double t_value = 0.0;
    std::size_t n = 0;

    bool has_pos = false;
    bool has_vel = false;
    bool has_ori = false;
    bool has_armed = false;
    bool has_crashed = false;
    bool has_battery = false;
    bool has_health = false;
    bool has_targets = false;

    while (true) {
        std::string field;
        if (!c.key(field)) return false;
        if (field == "type") {
            std::string value;
            if (!c.string(value)) return false;
            type_is_state = (value == "state");
            has_type = true;
            if (!type_is_state) return false;
        } else if (field == "t") {
            if (!c.number(t_value)) return false;
            has_t = true;
        } else if (field == "n") {
            if (!read_count(c, line.size(), n)) return false;
            has_n = true;
            out.resize(n);
        } else if (field == "pos") {
            if (!has_n || !read_vec3_array(c, n, out.x, out.y, out.z)) return false;
            has_pos = true;
        } else if (field == "vel") {
            if (!has_n || !read_vec3_array(c, n, out.vx, out.vy, out.vz)) return false;
            has_vel = true;
        } else if (field == "ori") {
            if (!has_n || !read_vec3_array(c, n, out.roll, out.pitch, out.yaw)) return false;
            has_ori = true;
        } else if (field == "armed") {
            if (!has_n || !read_bool_array(c, n, out.armed)) return false;
            has_armed = true;
        } else if (field == "crashed") {
            if (!has_n || !read_bool_array(c, n, out.crashed)) return false;
            has_crashed = true;
        } else if (field == "battery") {
            if (!has_n || !read_scalar_array(c, n, out.battery)) return false;
            has_battery = true;
        } else if (field == "health") {
            if (!has_n || !read_scalar_array(c, n, out.health)) return false;
            has_health = true;
        } else if (field == "targets") {
            if (!has_n ||
                !read_vec3_array(c, n, out.target_x, out.target_y, out.target_z)) {
                return false;
            }
            has_targets = true;
        } else if (!c.skip_value()) {
            return false;
        }

        c.skip_ws();
        if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
        if (c.p < c.end && *c.p == '}') { ++c.p; break; }
        return false;
    }

    if (!has_type || !type_is_state || !has_t || !has_n) return false;
    if (!has_pos || !has_vel || !has_ori || !has_armed || !has_crashed ||
        !has_battery || !has_health || !has_targets) {
        return false;
    }

    time = t_value;
    return true;
}

bool ProtocolDecoder::obstacles(
    std::string_view line, double& time, std::vector<Obstacle>& out
) {
    Cursor c{line.data(), line.data() + line.size()};
    if (!c.eat('{')) return false;

    bool has_type = false;
    bool type_is_obstacles = false;
    bool has_t = false;
    bool has_n = false;
    bool has_obstacles = false;
    double t_value = 0.0;
    std::size_t n = 0;
    std::vector<Obstacle> result;

    while (true) {
        std::string field;
        if (!c.key(field)) return false;
        if (field == "type") {
            std::string value;
            if (!c.string(value)) return false;
            type_is_obstacles = (value == "obstacles");
            has_type = true;
            if (!type_is_obstacles) return false;
        } else if (field == "t") {
            if (!c.number(t_value)) return false;
            has_t = true;
        } else if (field == "n") {
            if (!read_count(c, line.size(), n)) return false;
            has_n = true;
        } else if (field == "obstacles") {
            if (!c.eat('[')) return false;
            result.clear();
            c.skip_ws();
            if (c.p < c.end && *c.p == ']') {
                ++c.p;
            } else {
                while (true) {
                    Obstacle obstacle;
                    if (!read_obstacle(c, obstacle)) return false;
                    result.push_back(std::move(obstacle));
                    c.skip_ws();
                    if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
                    if (c.p < c.end && *c.p == ']') { ++c.p; break; }
                    return false;
                }
            }
            has_obstacles = true;
        } else if (!c.skip_value()) {
            return false;
        }

        c.skip_ws();
        if (c.p < c.end && *c.p == ',') { ++c.p; continue; }
        if (c.p < c.end && *c.p == '}') { ++c.p; break; }
        return false;
    }

    if (!has_type || !type_is_obstacles || !has_t || !has_n || !has_obstacles) {
        return false;
    }
    if (result.size() != n) return false;

    time = t_value;
    out = std::move(result);
    return true;
}

}  // namespace drone::net
