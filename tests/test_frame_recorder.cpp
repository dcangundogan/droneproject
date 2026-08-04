#include "net/frame_recorder.hpp"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

namespace {
std::vector<std::string> lines(const std::filesystem::path& path) {
    std::ifstream input(path);
    std::vector<std::string> result;
    for (std::string line; std::getline(input, line);) result.push_back(line);
    return result;
}
}

TEST_CASE("frame recorder preserves order and drains on stop", "[phase6][recorder]") {
    const auto path = std::filesystem::temp_directory_path() / "drone-recorder-test.jsonl";
    drone::net::FrameRecorder recorder(path, 256);
    recorder.start();
    for (int i = 0; i < 200; ++i) recorder.on_line("{\"i\":" + std::to_string(i) + "}");
    recorder.stop();
    const auto recorded = lines(path);
    REQUIRE(recorded.size() == 200);
    REQUIRE(recorded.front() == "{\"i\":0}");
    REQUIRE(recorded.back() == "{\"i\":199}");
    std::filesystem::remove(path);
}

TEST_CASE("frame recorder drops instead of blocking when saturated", "[phase6][recorder]") {
    drone::net::FrameRecorder recorder("unused.jsonl", 4);
    for (int i = 0; i < 10; ++i) recorder.on_line("{}");
    REQUIRE(recorder.dropped() == 6);
}
