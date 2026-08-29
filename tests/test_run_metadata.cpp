#include "app/run_metadata.hpp"

#include <catch2/catch_test_macros.hpp>
#include <picojson.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

TEST_CASE("P2 metadata sidecar records reproducibility and outcome fields", "[p2][run_metadata]") {
    const auto path = std::filesystem::path("p2_metadata_test.json");
    std::filesystem::remove(path);
    drone::RunnerOptions options;
    options.backend = drone::BackendSelection::cpu;
    options.neighbor_search = drone::NeighborSearch::spatial_grid;
    options.drones = 25U;
    options.duration = 10.0;
    options.seed = 7U;
    options.scenario = "showcase";
    options.scenario_loop = false;
    options.metrics_period = 0.25;
    options.metrics = "raw.csv";
    const char* argv[] = {"drone-sim", "--sim-duration", "10", "--metrics", "raw.csv"};

    auto metadata = drone::collect_run_metadata(
        options, drone::BackendKind::cpu_parallel,
        static_cast<int>(std::size(argv)), argv, *options.metrics);
    metadata.final_simulated_time = 10.0;
    metadata.run_id = "backend-cpu_n-25_scenario-showcase_seed-7";
    metadata.row_count = 41U;
    metadata.dropped_count = 0U;
    metadata.run_status = "success";
    metadata.failure_reason = "";
    drone::write_run_metadata(path, metadata);

    std::ifstream input(path, std::ios::binary);
    const std::string json{
        std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    picojson::value parsed;
    REQUIRE(picojson::parse(parsed, json).empty());
    const auto& root = parsed.get<picojson::object>();
    REQUIRE(root.at("schema").get<std::string>() == "p2-metadata-v1");
    REQUIRE(root.at("run_id").get<std::string>() ==
            "backend-cpu_n-25_scenario-showcase_seed-7");
    REQUIRE(root.at("command_line").get<std::string>().find("--metrics") != std::string::npos);
    REQUIRE_FALSE(root.at("utc_start").get<std::string>().empty());
    REQUIRE_FALSE(root.at("git_commit").get<std::string>().empty());
    REQUIRE(root.at("logical_core_count").get<double>() >= 1.0);
    REQUIRE_FALSE(root.at("preset").get<std::string>().empty());
    REQUIRE(root.at("raw_csv_path").get<std::string>() == "raw.csv");
    REQUIRE(root.at("raw_csv_schema").get<std::string>() == "p2-v1");
    REQUIRE(root.at("final_simulated_time").get<double>() == 10.0);
    REQUIRE(root.at("row_count").get<double>() == 41.0);
    REQUIRE(root.at("dropped_count").get<double>() == 0.0);
    REQUIRE(root.at("run_status").get<std::string>() == "success");
    REQUIRE(root.at("failure_reason").get<std::string>().empty());
    const auto& config = root.at("configuration").get<picojson::object>();
    REQUIRE(config.at("backend").get<std::string>() == "cpu");
    REQUIRE(config.at("neighbor_search").get<std::string>() == "grid");
    REQUIRE(config.at("drone_count").get<double>() == 25.0);
    REQUIRE(config.at("scenario").get<std::string>() == "showcase");
    REQUIRE(config.at("scenario_loop").get<bool>() == false);
    REQUIRE(config.at("seed").get<std::string>() == "7");
    REQUIRE(config.at("sim_duration").get<double>() == 10.0);
    REQUIRE(config.at("metrics_period").get<double>() == 0.25);
    input.close();
    std::filesystem::remove(path);
}

TEST_CASE("P2 default metadata path is adjacent to raw metrics", "[p2][run_metadata]") {
    REQUIRE(drone::default_metadata_path("runs/raw.csv") ==
            std::filesystem::path("runs/raw.csv.metadata.json"));
}
