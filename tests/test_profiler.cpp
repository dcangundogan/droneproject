#include "render/profiler.hpp"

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
    REQUIRE(profiler.mean(drone::render::Stage::opaque) == Approx(1.99));
    REQUIRE(profiler.p99(drone::render::Stage::opaque) == Approx(100.0));
    REQUIRE(profiler.last(drone::render::Stage::opaque) == Approx(100.0));
}

TEST_CASE("the window drops the oldest samples", "[r0][profiler]") {
    drone::render::Profiler profiler(4);
    for (double ms : {50.0, 1.0, 1.0, 1.0, 1.0}) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::pack, ms);
        profiler.end_frame();
    }
    // The 50 ms sample has aged out of a 4-frame window.
    REQUIRE(profiler.mean(drone::render::Stage::pack) == Approx(1.0));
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
    REQUIRE(profiler.mean(drone::render::Stage::shadow) == 0.0);
    REQUIRE(profiler.p99(drone::render::Stage::shadow) == 0.0);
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
    REQUIRE(text.find("# stage,mean_ms,p99_ms,frames,dropped") != std::string::npos);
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
    REQUIRE(profiler.last(drone::render::Stage::ui) > 0.0);
}
