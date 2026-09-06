#include "control/command_recording.hpp"
#include "sim/simulation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <filesystem>
#include <fstream>
#include <stdexcept>

TEST_CASE("R10 command sidecar preserves timestamps and resolved targets",
          "[r10][recording]") {
    const auto path = std::filesystem::temp_directory_path() /
        "drone-r10-command-sidecar.jsonl";
    std::filesystem::remove(path);

    drone::GroupRegistry groups;
    const auto group = groups.create("Survey");
    REQUIRE(group.has_value());
    REQUIRE(groups.assign(*group, std::array<std::size_t, 3>{4, 1, 3}, 6));
    {
        drone::CommandSidecarRecorder recorder(path);
        recorder.record(
            {drone::CommandType::move_to,
             {drone::CommandTargetKind::group, *group, 0},
             {.x = 12.5F, .y = -3.0F, .z = 8.0F}},
            {}, groups, 6, 2.25);
        recorder.stop();
        REQUIRE(recorder.dropped() == 0);
    }

    const auto commands = drone::load_command_sidecar(path);
    REQUIRE(commands.size() == 1);
    REQUIRE(commands[0].timestamp == 2.25);
    REQUIRE(commands[0].request.type == drone::CommandType::move_to);
    REQUIRE(commands[0].request.target.kind ==
            drone::CommandTargetKind::selection);
    REQUIRE(commands[0].selection_snapshot ==
            std::vector<std::size_t>{1, 3, 4});
    REQUIRE(commands[0].request.parameters.x == Catch::Approx(12.5F));
    REQUIRE(commands[0].request.parameters.y == Catch::Approx(-3.0F));
    REQUIRE(commands[0].request.parameters.z == Catch::Approx(8.0F));
    std::filesystem::remove(path);
}

TEST_CASE("R10 command sidecar playback reuses the ordinary command queue",
          "[r10][recording][commands]") {
    drone::RecordedCommand command;
    command.timestamp = 0.5;
    command.request = {
        drone::CommandType::set_speed,
        {drone::CommandTargetKind::selection, 0, 0}, {.value = 2.25F}};
    command.selection_snapshot = {1};
    drone::CommandSidecarPlayback playback({command});
    drone::CommandCenter center;
    drone::Simulation simulation(2);

    playback.tick(center, 2, 0.49);
    REQUIRE(center.history().empty());
    playback.tick(center, 2, 0.5);
    REQUIRE(playback.finished());
    REQUIRE(center.history().size() == 1);
    REQUIRE(center.history().back().issued_at == 0.5);
    center.tick(simulation, 0.5);
    center.tick(simulation, 0.52);
    REQUIRE(simulation.speed_limit(1) == Catch::Approx(2.25F));
    REQUIRE(simulation.speed_limit(0) != Catch::Approx(2.25F));
}

TEST_CASE("R10 malformed command sidecars cannot affect protocol-v1",
          "[r10][recording]") {
    const auto path = std::filesystem::temp_directory_path() /
        "drone-r10-bad-command-sidecar.jsonl";
    {
        std::ofstream output(path, std::ios::trunc);
        output << R"({"v":1,"kind":"command","t":0,"command":"teleport"})"
               << '\n';
    }
    REQUIRE_THROWS_AS(drone::load_command_sidecar(path), std::runtime_error);
    std::filesystem::remove(path);
}

TEST_CASE("A1 priority round-trips through the sidecar", "[a1][recording]") {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "a1-priority.jsonl";
    std::filesystem::remove(path);

    drone::GroupRegistry groups;
    drone::CommandRequest request{
        drone::CommandType::land, {drone::CommandTargetKind::all}, {},
        drone::CommandPriority::immediate};
    {
        drone::CommandSidecarRecorder recorder(path);
        recorder.record(request, {}, groups, 8, 1.0);
        recorder.stop();
    }

    const std::vector<drone::RecordedCommand> loaded =
        drone::load_command_sidecar(path);
    REQUIRE(loaded.size() == 1U);
    REQUIRE(loaded.front().request.priority == drone::CommandPriority::immediate);
    std::filesystem::remove(path);
}

TEST_CASE("A1 a sidecar without a priority field loads as normal", "[a1][recording]") {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "a1-legacy.jsonl";
    {
        std::ofstream out(path, std::ios::trunc);
        // A line written before this change: no "priority" key. The envelope
        // matches CommandSidecarRecorder::record as it stood at c1f5d01.
        out << R"({"v":1,"kind":"command","t":1,"command":"land","target":"all")"
               R"(,"drone":0,"x":0,"y":0,"z":0,"value":0,"indices":[]})" << '\n';
    }
    const std::vector<drone::RecordedCommand> loaded =
        drone::load_command_sidecar(path);
    REQUIRE(loaded.size() == 1U);
    REQUIRE(loaded.front().request.priority == drone::CommandPriority::normal);
    std::filesystem::remove(path);
}
