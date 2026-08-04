#include "render/replay/source.hpp"

#include "net/protocol.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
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

// Overwrites `size` bytes of `sidecar` at `offset`, simulating a corrupted
// .dvr header field while leaving the rest of the file intact. Offsets
// match the sidecar header layout this task documents: char magic[4] (0),
// uint32 format_version (4), uint64 source_size (8), int64 source_mtime
// (16), uint64 frames (24), uint64 count (32) -- pinned on the production
// side by static_asserts on offsetof(SidecarHeader, ...) in source.cpp.
void corrupt_sidecar_bytes(
    const std::filesystem::path& sidecar, std::streamoff offset, const void* data,
    std::size_t size
) {
    std::fstream file(sidecar, std::ios::binary | std::ios::in | std::ios::out);
    REQUIRE(file.is_open());
    file.seekp(offset);
    file.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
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

    // Compare every retained field across every frame between the cached
    // load and an independent direct parse of identical content -- the
    // spot checks above alone would miss, e.g., a swapped pos_y_/pos_z_
    // between write_cache and load_from_cache.
    {
        const auto direct_copy =
            std::filesystem::temp_directory_path() / "replay_cache_direct.jsonl";
        // Some libstdc++ builds don't honour overwrite_existing reliably
        // against a leftover file from a prior run, so remove it first.
        std::filesystem::remove(direct_copy);
        std::filesystem::copy_file(
            path, direct_copy, std::filesystem::copy_options::overwrite_existing
        );
        std::filesystem::remove(std::filesystem::path(direct_copy).concat(".dvr"));
        drone::render::ReplaySource direct(direct_copy);
        REQUIRE_FALSE(direct.stats().from_cache);
        REQUIRE(direct.stats().frames == warm.stats().frames);

        for (std::size_t f = 0; f < direct.stats().frames; ++f) {
            const double t = static_cast<double>(f) / 30.0;
            direct.seek(t);
            warm.seek(t);
            const auto a = direct.current();
            const auto b = warm.current();
            REQUIRE(a.count == b.count);
            for (std::size_t i = 0; i < a.count; ++i) {
                REQUIRE(a.x[i] == b.x[i]);
                REQUIRE(a.y[i] == b.y[i]);
                REQUIRE(a.z[i] == b.z[i]);
                REQUIRE(a.yaw[i] == b.yaw[i]);
                REQUIRE(a.armed[i] == b.armed[i]);
                REQUIRE(a.crashed[i] == b.crashed[i]);
            }
        }
    }

    // A stale sidecar must be rejected rather than silently believed.
    {
        std::ofstream corrupt(sidecar, std::ios::binary | std::ios::trunc);
        corrupt << "XXXX garbage";
    }
    drone::render::ReplaySource rebuilt(path);
    REQUIRE_FALSE(rebuilt.stats().from_cache);
    REQUIRE(rebuilt.stats().frames == cold.frames);
    REQUIRE(std::filesystem::exists(sidecar));  // rebuilt with a fresh, valid sidecar

    // A full-length header with a corrupted magic must be rejected too --
    // "XXXX garbage" above is only 12 bytes and never reaches this check.
    {
        const char bad_magic[4] = {'X', 'X', 'X', 'X'};
        corrupt_sidecar_bytes(sidecar, 0, bad_magic, sizeof(bad_magic));
        drone::render::ReplaySource source(path);
        REQUIRE_FALSE(source.stats().from_cache);
        REQUIRE(source.stats().frames == cold.frames);
    }

    // A mismatched format_version must be rejected.
    {
        const std::uint32_t bad_version = 99;
        corrupt_sidecar_bytes(sidecar, 4, &bad_version, sizeof(bad_version));
        drone::render::ReplaySource source(path);
        REQUIRE_FALSE(source.stats().from_cache);
        REQUIRE(source.stats().frames == cold.frames);
    }

    // A mismatched source_size must be rejected.
    {
        const std::uint64_t bad_size = 123456789ULL;
        corrupt_sidecar_bytes(sidecar, 8, &bad_size, sizeof(bad_size));
        drone::render::ReplaySource source(path);
        REQUIRE_FALSE(source.stats().from_cache);
        REQUIRE(source.stats().frames == cold.frames);
    }

    // A mismatched source_mtime must be rejected.
    {
        const std::int64_t bad_mtime = 123456789LL;
        corrupt_sidecar_bytes(sidecar, 16, &bad_mtime, sizeof(bad_mtime));
        drone::render::ReplaySource source(path);
        REQUIRE_FALSE(source.stats().from_cache);
        REQUIRE(source.stats().frames == cold.frames);
    }

    // A header with valid magic/version/size/mtime but a corrupted `frames`
    // must fall back to re-parsing and yield correct data -- not throw a
    // wrong exception type out of the constructor, and not hand the
    // renderer a FrameView pointing past undersized buffers. This is the
    // case the Critical review finding targeted.
    {
        const std::uint64_t bad_frames = 0xFFFFFFFFULL;
        corrupt_sidecar_bytes(sidecar, 24, &bad_frames, sizeof(bad_frames));
        drone::render::ReplaySource source(path);
        REQUIRE_FALSE(source.stats().from_cache);
        REQUIRE(source.stats().frames == cold.frames);
        REQUIRE(source.current().z[5] == 5.0F);
    }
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
