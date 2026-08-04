#include "net/protocol.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

drone::SwarmState make_state(std::size_t count) {
    drone::SwarmState state;
    state.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto f = static_cast<float>(i);
        state.x[i] = f * 1.5F;      state.y[i] = f * -2.25F;   state.z[i] = 8.0F + f;
        state.vx[i] = 0.1F * f;     state.vy[i] = -0.2F * f;   state.vz[i] = 0.3F * f;
        state.roll[i] = 0.01F * f;  state.pitch[i] = -0.02F * f; state.yaw[i] = 0.03F * f;
        state.target_x[i] = f;      state.target_y[i] = -f;    state.target_z[i] = 8.0F;
        state.battery[i] = 100.0F - 0.001F * f;
        state.health[i] = 99.5F - 0.002F * f;
        state.armed[i] = static_cast<unsigned char>(i % 2);
        state.crashed[i] = static_cast<unsigned char>(i % 3 == 0 ? 1 : 0);
    }
    return state;
}

void require_bitwise_equal(const drone::SwarmState& a, const drone::SwarmState& b) {
    REQUIRE(a.size() == b.size());
    const auto same = [](const auto& lhs, const auto& rhs) {
        return std::memcmp(lhs.data(), rhs.data(), lhs.size() * sizeof(lhs[0])) == 0;
    };
    REQUIRE(same(a.x, b.x));       REQUIRE(same(a.y, b.y));
    REQUIRE(same(a.z, b.z));       REQUIRE(same(a.vx, b.vx));
    REQUIRE(same(a.vy, b.vy));     REQUIRE(same(a.vz, b.vz));
    REQUIRE(same(a.roll, b.roll)); REQUIRE(same(a.pitch, b.pitch));
    REQUIRE(same(a.yaw, b.yaw));   REQUIRE(same(a.battery, b.battery));
    REQUIRE(same(a.health, b.health));
    REQUIRE(same(a.target_x, b.target_x));
    REQUIRE(same(a.target_y, b.target_y));
    REQUIRE(same(a.target_z, b.target_z));
    REQUIRE(same(a.armed, b.armed));
    REQUIRE(same(a.crashed, b.crashed));
}

}  // namespace

TEST_CASE("state round-trips the encoder bitwise", "[r0][protocol-decoder]") {
    for (const std::size_t count : {std::size_t{1}, std::size_t{25}, std::size_t{10000}}) {
        const auto original = make_state(count);
        drone::net::ProtocolEncoder encoder(count);
        const std::string line = encoder.state(12.25, original);

        REQUIRE(drone::net::ProtocolDecoder::peek(line)
                == drone::net::EnvelopeType::state);

        double time = 0.0;
        drone::SwarmState decoded;
        REQUIRE(drone::net::ProtocolDecoder::state(line, time, decoded));
        REQUIRE(time == 12.25);
        require_bitwise_equal(original, decoded);
    }
}

TEST_CASE("meta round-trips including a null scenario", "[r0][protocol-decoder]") {
    drone::net::ProtocolEncoder encoder(4);
    drone::net::Meta out;

    const std::string named = encoder.meta({123.5, "showcase", 0.004, 25});
    REQUIRE(drone::net::ProtocolDecoder::meta(named, out));
    REQUIRE(out.start_time == 123.5);
    REQUIRE(out.scenario.has_value());
    REQUIRE(*out.scenario == "showcase");
    REQUIRE(out.sim_dt == 0.004);
    REQUIRE(out.n == 25);

    const std::string anonymous = encoder.meta({0.0, std::nullopt, 0.004, 3});
    REQUIRE(drone::net::ProtocolDecoder::meta(anonymous, out));
    REQUIRE_FALSE(out.scenario.has_value());
}

TEST_CASE("obstacles round-trip every shape and optional field",
          "[r0][protocol-decoder]") {
    std::vector<drone::Obstacle> original;
    auto sphere = drone::Obstacle::sphere({1.0F, 2.0F, 3.0F}, 4.5F);
    sphere.stable_id = "obs-1";
    auto cylinder = drone::Obstacle::cylinder({-5.0F, 6.0F, 0.0F}, 2.0F, 9.0F);
    cylinder.stable_id = "obs-2";
    cylinder.subtype = "tree";
    cylinder.variant = 2;
    auto box = drone::Obstacle::box({7.0F, -8.0F, 5.0F}, {3.0F, 4.0F, 5.0F});
    box.stable_id = "obs-3";
    box.subtype = "house";
    box.variant = 0;
    original = {sphere, cylinder, box};

    drone::net::ProtocolEncoder encoder(8);
    const std::string line = encoder.obstacles(1.0, original);
    REQUIRE(drone::net::ProtocolDecoder::peek(line)
            == drone::net::EnvelopeType::obstacles);

    double time = 0.0;
    std::vector<drone::Obstacle> decoded;
    REQUIRE(drone::net::ProtocolDecoder::obstacles(line, time, decoded));
    REQUIRE(time == 1.0);
    REQUIRE(decoded.size() == 3);

    REQUIRE(decoded[0].type == drone::ObstacleType::sphere);
    REQUIRE(decoded[0].radius == 4.5F);
    REQUIRE(decoded[0].stable_id == "obs-1");
    REQUIRE(decoded[0].subtype.empty());
    REQUIRE(decoded[0].variant == -1);

    REQUIRE(decoded[1].type == drone::ObstacleType::cylinder);
    REQUIRE(decoded[1].radius == 2.0F);
    // The encoder emits height = half_height * 2 (protocol.cpp:147).
    REQUIRE(decoded[1].half_height == 4.5F);
    REQUIRE(decoded[1].subtype == "tree");
    REQUIRE(decoded[1].variant == 2);

    REQUIRE(decoded[2].type == drone::ObstacleType::box);
    REQUIRE(decoded[2].extents.x == 3.0F);
    REQUIRE(decoded[2].extents.y == 4.0F);
    REQUIRE(decoded[2].extents.z == 5.0F);
    REQUIRE(decoded[2].variant == 0);
}

TEST_CASE("malformed lines are rejected without throwing",
          "[r0][protocol-decoder]") {
    double time = 0.0;
    drone::SwarmState state;
    std::vector<drone::Obstacle> obstacles;

    const char* bad_states[] = {
        "",
        "   ",
        "not json at all",
        R"({"type":"state","t":1.0,"n":2,"pos":[[0,0,0]]})",   // n disagrees with pos
        R"({"type":"state","t":1.0,"n":1})",                    // required key missing
        R"({"type":"state","t":1.0,"n":1,"pos":[[0,0)",         // truncated mid-array
    };
    for (const char* line : bad_states) {
        REQUIRE_FALSE(drone::net::ProtocolDecoder::state(line, time, state));
    }

    REQUIRE(drone::net::ProtocolDecoder::peek("{\"type\":\"banana\"}")
            == drone::net::EnvelopeType::unknown);
    REQUIRE(drone::net::ProtocolDecoder::peek("") == drone::net::EnvelopeType::unknown);
    REQUIRE_FALSE(drone::net::ProtocolDecoder::obstacles("{}", time, obstacles));
    drone::net::Meta meta;
    REQUIRE_FALSE(drone::net::ProtocolDecoder::meta("{}", meta));
}

TEST_CASE("non-finite input is encoded as zero and decodes as zero",
          "[r0][protocol-decoder]") {
    // ProtocolEncoder::number maps non-finite to 0.0 (protocol.cpp:22). The
    // decoder therefore cannot and must not recover NaN; freeze that contract.
    drone::SwarmState original;
    original.resize(1);
    original.x[0] = std::numeric_limits<float>::quiet_NaN();
    original.y[0] = std::numeric_limits<float>::infinity();

    drone::net::ProtocolEncoder encoder(1);
    const std::string line = encoder.state(0.0, original);
    double time = 0.0;
    drone::SwarmState decoded;
    REQUIRE(drone::net::ProtocolDecoder::state(line, time, decoded));
    REQUIRE(decoded.x[0] == 0.0F);
    REQUIRE(decoded.y[0] == 0.0F);
}

TEST_CASE("an oversized n on a state line is rejected without UB",
          "[r0][protocol-decoder]") {
    // A finite double that overflows the std::size_t cast outright: casting
    // it unguarded is UB per [conv.fpint].
    double time = 0.0;
    drone::SwarmState state;
    REQUIRE_FALSE(drone::net::ProtocolDecoder::state(
        R"({"type":"state","t":1.0,"n":1e300})", time, state));

    // A value that casts cleanly but is wildly larger than this short line
    // could ever encode; must be rejected before SwarmState::resize ever
    // reaches AlignedAllocator::allocate (which throws for this size).
    REQUIRE_FALSE(drone::net::ProtocolDecoder::state(
        R"({"type":"state","t":1.0,"n":99999999999})", time, state));

    // Same guard applies to meta and obstacles.
    drone::net::Meta meta;
    REQUIRE_FALSE(drone::net::ProtocolDecoder::meta(
        R"({"type":"meta","start_time":0.0,"scenario":null,"sim_dt":0.004,)"
        R"("n":1e300})",
        meta));
    std::vector<drone::Obstacle> obstacles;
    REQUIRE_FALSE(drone::net::ProtocolDecoder::obstacles(
        R"({"type":"obstacles","t":0.0,"n":1e300,"obstacles":[]})", time,
        obstacles));
}

TEST_CASE("a deeply nested unknown value is rejected without stack overflow",
          "[r0][protocol-decoder]") {
    // Thousands of unmatched '[' under an unknown key must not recurse the
    // call stack to death; skip_value's depth bound must trip well before
    // that and return false.
    double time = 0.0;
    drone::SwarmState state;
    std::string line = R"({"type":"state","t":1.0,"n":0,"unknown":)";
    line.append(100000, '[');
    REQUIRE_FALSE(drone::net::ProtocolDecoder::state(line, time, state));
}
