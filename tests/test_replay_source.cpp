#include "render/replay/source.hpp"

#include "net/protocol.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>

using Catch::Approx;

namespace {

// Writes meta + `frames` state envelopes at 30 Hz, drone i at z = frame + i.
std::filesystem::path write_fixture(
    const std::string& name, std::size_t count, std::size_t frames,
    const std::string& trailing = ""
) {
    const auto path = std::filesystem::temp_directory_path() / name;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    drone::net::ProtocolEncoder encoder(count);
    out << encoder.meta({0.0, "none", 0.004, count}) << '\n';
    drone::SwarmState state;
    state.resize(count);
    for (std::size_t f = 0; f < frames; ++f) {
        for (std::size_t i = 0; i < count; ++i) {
            state.x[i] = static_cast<float>(i);
            state.z[i] = static_cast<float>(f + i);
            state.yaw[i] = 0.5F * static_cast<float>(f);
            state.armed[i] = 1;
        }
        out << encoder.state(static_cast<double>(f) / 30.0, state) << '\n';
    }
    out << trailing;
    out.close();
    std::filesystem::remove(std::filesystem::path(path).concat(".dvr"));
    return path;
}

}  // namespace

TEST_CASE("replay decodes frames and reports duration", "[r0][replay]") {
    const auto path = write_fixture("replay_basic.jsonl", 4, 10);
    drone::render::ReplaySource source(path);
    REQUIRE(source.stats().frames == 10);
    REQUIRE(source.stats().skipped_lines == 0);
    REQUIRE(source.stats().duration == Approx(9.0 / 30.0));
    REQUIRE(source.meta().n == 4);
    REQUIRE(source.meta().scenario.has_value());

    const auto frame = source.current();
    REQUIRE(frame.count == 4);
    REQUIRE(frame.z[0] == 0.0F);
    REQUIRE(frame.z[3] == 3.0F);
}

TEST_CASE("advance walks frames at the configured speed", "[r0][replay]") {
    const auto path = write_fixture("replay_advance.jsonl", 2, 10);
    drone::render::ReplaySource source(path);
    source.set_loop(false);

    source.advance(3.0 / 30.0);
    REQUIRE(source.position() == Approx(3.0 / 30.0));
    REQUIRE(source.current().z[0] == 3.0F);

    source.set_speed(2.0);
    source.advance(2.0 / 30.0);          // 2 wall frames at 2x = 4 sim frames
    REQUIRE(source.current().z[0] == 7.0F);

    // Clamped at both ends of the speed range.
    source.set_speed(99.0);
    REQUIRE(source.speed() == Approx(4.0));
    source.set_speed(0.0);
    REQUIRE(source.speed() == Approx(0.25));
}

TEST_CASE("paused, seek, and loop behave", "[r0][replay]") {
    const auto path = write_fixture("replay_controls.jsonl", 2, 10);
    drone::render::ReplaySource source(path);

    source.set_paused(true);
    source.advance(1.0);
    REQUIRE(source.position() == Approx(0.0));

    source.set_paused(false);
    source.seek(5.0 / 30.0);
    REQUIRE(source.current().z[0] == 5.0F);

    // Looping wraps rather than clamping; this is what lets a 10 s fixture
    // cover a 30 s profiling window.
    source.set_loop(true);
    source.seek(0.0);
    source.advance(11.0 / 30.0);
    REQUIRE(source.position() < source.stats().duration);

    source.set_loop(false);
    source.seek(0.0);
    source.advance(100.0);
    REQUIRE(source.position() == Approx(source.stats().duration));
}

TEST_CASE("a truncated final line is skipped, not fatal", "[r0][replay]") {
    // A recording killed mid-write is normal, not an error.
    const auto path = write_fixture(
        "replay_truncated.jsonl", 3, 5, R"({"type":"state","t":9.9,"n":3,"pos":[[0,0)");
    drone::render::ReplaySource source(path);
    REQUIRE(source.stats().frames == 5);
    REQUIRE(source.stats().skipped_lines == 1);
}

TEST_CASE("the sidecar cache reproduces a direct parse", "[r0][replay]") {
    const auto path = write_fixture("replay_cache.jsonl", 6, 8);
    const auto sidecar = std::filesystem::path(path).concat(".dvr");

    drone::render::ReplayStats cold{};
    {
        drone::render::ReplaySource source(path);
        cold = source.stats();
        REQUIRE_FALSE(cold.from_cache);
    }
    REQUIRE(std::filesystem::exists(sidecar));

    drone::render::ReplaySource warm(path);
    REQUIRE(warm.stats().from_cache);
    REQUIRE(warm.stats().frames == cold.frames);
    REQUIRE(warm.stats().duration == Approx(cold.duration));
    REQUIRE(warm.current().z[5] == 5.0F);

    // A stale sidecar must be rejected rather than silently believed.
    {
        std::ofstream corrupt(sidecar, std::ios::binary | std::ios::trunc);
        corrupt << "XXXX garbage";
    }
    drone::render::ReplaySource rebuilt(path);
    REQUIRE_FALSE(rebuilt.stats().from_cache);
    REQUIRE(rebuilt.stats().frames == cold.frames);
}

TEST_CASE("obstacles envelopes are retained", "[r0][replay]") {
    const auto path = std::filesystem::temp_directory_path() / "replay_obs.jsonl";
    {
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        drone::net::ProtocolEncoder encoder(1);
        out << encoder.meta({0.0, std::nullopt, 0.004, 1}) << '\n';
        auto tree = drone::Obstacle::cylinder({1.0F, 2.0F, 0.0F}, 1.5F, 12.0F);
        tree.stable_id = "obs-1";
        tree.subtype = "tree";
        tree.variant = 1;
        std::vector<drone::Obstacle> list{tree};
        out << encoder.obstacles(0.0, list) << '\n';
        drone::SwarmState state;
        state.resize(1);
        out << encoder.state(0.0, state) << '\n';
    }
    std::filesystem::remove(std::filesystem::path(path).concat(".dvr"));
    drone::render::ReplaySource source(path);
    REQUIRE(source.obstacles().size() == 1);
    REQUIRE(source.obstacles()[0].subtype == "tree");
    REQUIRE(source.obstacles()[0].variant == 1);
}

TEST_CASE("an unreadable path throws", "[r0][replay]") {
    REQUIRE_THROWS_AS(
        drone::render::ReplaySource("does/not/exist.jsonl"), std::runtime_error);
}
