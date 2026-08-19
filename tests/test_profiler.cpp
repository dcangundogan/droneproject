#include "render/profiler.hpp"
#include "support/allocation_probe.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>

using Catch::Approx;

TEST_CASE("mean and p99 over a known distribution", "[r0][profiler]") {
    drone::render::Profiler profiler(100);
    // 99 frames at 1 ms and 1 frame at 100 ms.
    for (int i = 0; i < 99; ++i) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::opaque, 1.0);
        profiler.end_frame();
    }
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::opaque, 100.0);
    profiler.end_frame();

    REQUIRE(profiler.frames() == 100);
    REQUIRE(profiler.mean_cpu(drone::render::Stage::opaque) == Approx(1.99));
    REQUIRE(profiler.p99_cpu(drone::render::Stage::opaque) == Approx(100.0));
    REQUIRE(profiler.last_cpu(drone::render::Stage::opaque) == Approx(100.0));
}

TEST_CASE("the window drops the oldest samples", "[r0][profiler]") {
    drone::render::Profiler profiler(4);
    for (double ms : {50.0, 1.0, 1.0, 1.0, 1.0}) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::pack, ms);
        profiler.end_frame();
    }
    // The 50 ms sample has aged out of a 4-frame window.
    REQUIRE(profiler.mean_cpu(drone::render::Stage::pack) == Approx(1.0));
    REQUIRE(profiler.frames() == 5);
}

TEST_CASE("dropped frames count against the 60 FPS budget", "[r0][profiler]") {
    drone::render::Profiler profiler(16);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 10.0);
    profiler.end_frame();
    REQUIRE(profiler.dropped() == 0);

    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 20.0);
    profiler.end_frame();
    REQUIRE(profiler.dropped() == 1);
}

TEST_CASE("an empty stage reports zero, not NaN", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    REQUIRE(profiler.mean_cpu(drone::render::Stage::shadow) == 0.0);
    REQUIRE(profiler.p99_cpu(drone::render::Stage::shadow) == 0.0);
    REQUIRE(profiler.frames() == 0);
    REQUIRE(profiler.dropped() == 0);
}

TEST_CASE("csv contains per-frame rows and a summary", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::opaque, 4.0);
    profiler.add_gpu_sample(drone::render::Stage::opaque, 3.0);
    profiler.end_frame();

    const auto path = std::filesystem::temp_directory_path() / "profiler.csv";
    profiler.write_csv(path);

    std::ifstream in(path);
    std::stringstream body;
    body << in.rdbuf();
    const std::string text = body.str();
    REQUIRE(text.find("frame,stage,cpu_ms,gpu_ms") != std::string::npos);
    REQUIRE(text.find("opaque") != std::string::npos);
    REQUIRE(text.find("# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped") != std::string::npos);
}

TEST_CASE("ScopedCpuTimer records a positive span", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    {
        drone::render::ScopedCpuTimer timer(profiler, drone::render::Stage::ui);
        volatile double sink = 0.0;
        for (int i = 0; i < 200000; ++i) sink += static_cast<double>(i);
        (void)sink;
    }
    profiler.end_frame();
    REQUIRE(profiler.last_cpu(drone::render::Stage::ui) > 0.0);
}

TEST_CASE("CPU and GPU samples are tracked separately", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::opaque, 4.0);
    profiler.add_gpu_sample(drone::render::Stage::opaque, 10.0);
    profiler.end_frame();

    REQUIRE(profiler.mean_cpu(drone::render::Stage::opaque) == Approx(4.0));
    REQUIRE(profiler.mean_gpu(drone::render::Stage::opaque) == Approx(10.0));
    REQUIRE(profiler.last_cpu(drone::render::Stage::opaque) == Approx(4.0));
    REQUIRE(profiler.last_gpu(drone::render::Stage::opaque) == Approx(10.0));
}

TEST_CASE("conditionally-sampled stages track only real samples", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    // Frame 0: sample both frame and shadow
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 5.0);
    profiler.add_cpu_sample(drone::render::Stage::shadow, 10.0);
    profiler.end_frame();

    // Frame 1: sample only frame (shadow skipped)
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 6.0);
    profiler.end_frame();

    // Frame 2: sample both again
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 7.0);
    profiler.add_cpu_sample(drone::render::Stage::shadow, 15.0);
    profiler.end_frame();

    // frame was sampled in all 3 frames: mean = (5+6+7)/3
    REQUIRE(profiler.mean_cpu(drone::render::Stage::frame) == Approx(6.0));

    // shadow was sampled in only 2 frames: mean = (10+15)/2
    REQUIRE(profiler.mean_cpu(drone::render::Stage::shadow) == Approx(12.5));
}

TEST_CASE("csv frame numbers are chronological and exact", "[r0][profiler]") {
    drone::render::Profiler profiler(4);
    // Add 6 frames (wraps the 4-frame ring)
    for (int i = 0; i < 6; ++i) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::frame, static_cast<double>(i));
        profiler.end_frame();
    }

    const auto path = std::filesystem::temp_directory_path() / "profiler_frame_test.csv";
    profiler.write_csv(path);

    std::ifstream in(path);
    std::stringstream body;
    body << in.rdbuf();
    const std::string text = body.str();

    // Extract frame numbers from CSV (skip header and summary)
    std::istringstream iss(text);
    std::string line;
    std::vector<std::uint64_t> csv_frames;

    // Skip header
    std::getline(iss, line);

    // Read every live stage row for the four retained frames, then stop before
    // the summary. Keep this derived from the enum as profiler stages evolve.
    const int expected_rows = 4 * static_cast<int>(drone::render::Stage::count_);
    int row_count = 0;
    while (std::getline(iss, line) && row_count < expected_rows) {
        if (line.empty() || line[0] == '#') break;

        // Parse frame number from line
        std::size_t comma_pos = line.find(',');
        if (comma_pos != std::string::npos) {
            std::uint64_t frame_num = std::stoull(line.substr(0, comma_pos));
            csv_frames.push_back(frame_num);
            row_count++;
        }
    }

    // The ring has 4 entries, we wrote 6 frames, so CSV has frames 2-5
    // Every registered stage contributes one row per retained frame.
    // Extract unique frame numbers in order
    std::vector<std::uint64_t> unique_frames;
    for (auto f : csv_frames) {
        if (unique_frames.empty() || unique_frames.back() != f) {
            unique_frames.push_back(f);
        }
    }

    // Should have exactly 4 unique frames: 2, 3, 4, 5
    REQUIRE(unique_frames.size() == 4);
    REQUIRE(unique_frames[0] == 2);
    REQUIRE(unique_frames[1] == 3);
    REQUIRE(unique_frames[2] == 4);
    REQUIRE(unique_frames[3] == 5);
}

TEST_CASE("p99_cpu is correct for a stage sampled every other frame", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    // Frame 0: shadow sampled.
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::shadow, 10.0);
    profiler.end_frame();
    // Frame 1: shadow skipped.
    profiler.begin_frame();
    profiler.end_frame();
    // Frame 2: shadow sampled.
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::shadow, 15.0);
    profiler.end_frame();

    // Only two real samples exist for shadow (10.0, 15.0). With a shared
    // ring indexed by global frame position, p99 would read the
    // never-written slot at physical index 1 instead of the real 15.0.
    REQUIRE(profiler.p99_cpu(drone::render::Stage::shadow) == Approx(15.0));
}

TEST_CASE("last_cpu holds the most recent real sample across skipped frames", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::shadow, 42.0);
    profiler.end_frame();

    // Two frames go by without sampling shadow at all.
    for (int i = 0; i < 2; ++i) {
        profiler.begin_frame();
        profiler.end_frame();
    }

    REQUIRE(profiler.last_cpu(drone::render::Stage::shadow) == Approx(42.0));
}

TEST_CASE("mean_cpu on a sparse stage reflects only samples live after the ring wraps", "[r0][profiler]") {
    drone::render::Profiler profiler(4);
    const double values[] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
    // shadow is sampled on every other frame across 12 frames: 6 real
    // samples land in shadow's own 4-slot ring, wrapping it once.
    for (int i = 0; i < 12; ++i) {
        profiler.begin_frame();
        if (i % 2 == 0) {
            profiler.add_cpu_sample(drone::render::Stage::shadow, values[i / 2]);
        }
        profiler.end_frame();
    }

    // Only the last 4 real samples (3, 4, 5, 6) are still live in the window.
    REQUIRE(profiler.mean_cpu(drone::render::Stage::shadow) == Approx(4.5));
}

TEST_CASE("a stage never sampled reports zero across all six accessors", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 5.0);
    profiler.end_frame();

    REQUIRE(profiler.mean_cpu(drone::render::Stage::ui) == 0.0);
    REQUIRE(profiler.mean_gpu(drone::render::Stage::ui) == 0.0);
    REQUIRE(profiler.p99_cpu(drone::render::Stage::ui) == 0.0);
    REQUIRE(profiler.p99_gpu(drone::render::Stage::ui) == 0.0);
    REQUIRE(profiler.last_cpu(drone::render::Stage::ui) == 0.0);
    REQUIRE(profiler.last_gpu(drone::render::Stage::ui) == 0.0);
}

TEST_CASE("stage names are stable and complete", "[r0][profiler]") {
    // The HUD labels rows by these names; a missing entry would render blank.
    for (int i = 0; i < static_cast<int>(drone::render::Stage::count_); ++i) {
        const char* name =
            drone::render::Profiler::stage_name(static_cast<drone::render::Stage>(i));
        REQUIRE(name != nullptr);
        REQUIRE(std::string(name).size() > 0);
    }
}

TEST_CASE("R10 telemetry is an independent sparse profiler stage",
          "[r10][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 4.0);
    profiler.add_cpu_sample(drone::render::Stage::telemetry, 0.4);
    profiler.end_frame();
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 5.0);
    profiler.end_frame();
    REQUIRE(profiler.mean_cpu(drone::render::Stage::telemetry) == 0.4);
    REQUIRE(std::string(drone::render::Profiler::stage_name(
                drone::render::Stage::telemetry)) == "telemetry");
}

TEST_CASE("HUD percentile queries reuse preallocated scratch", "[r6][allocation][profiler]") {
    drone::render::Profiler profiler(64);
    for (int i = 0; i < 64; ++i) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::frame, i * 0.1);
        profiler.add_gpu_sample(drone::render::Stage::opaque, i * 0.2);
        profiler.end_frame();
    }

    drone::test::begin_allocation_probe();
    for (int i = 0; i < 100; ++i) {
        static_cast<void>(profiler.p99_cpu(drone::render::Stage::frame));
        static_cast<void>(profiler.p99_gpu(drone::render::Stage::opaque));
    }
    const auto allocations = drone::test::end_allocation_probe();
    REQUIRE(allocations == 0);
}
