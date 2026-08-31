#pragma once

#include "app/options.hpp"
#include "core/backend.hpp"

#include <cstddef>
#include <filesystem>
#include <string>

namespace drone {

struct RunMetadata {
    std::string run_id;
    std::string command_line;
    std::string utc_start;
    std::string git_commit;
    std::string git_status;
    std::string os;
    std::string cpu_model;
    std::size_t logical_core_count = 0;
    std::string gpu_model = "unavailable";
    std::string cuda_toolkit = "unavailable";
    std::string cuda_driver = "unavailable";
    std::string compiler;
    std::string cmake_version;
    std::string preset;
    std::string build_type;
    std::filesystem::path raw_csv_path;
    std::string backend;
    std::string neighbor_search;
    std::string controller = "apf-full";
    std::string formation_spacing = "automatic";
    std::size_t drone_count = 0;
    std::string scenario;
    bool scenario_loop = true;
    std::uint64_t seed = 42U;
    double sim_duration = 0.0;
    double metrics_period = 0.25;
    double final_simulated_time = 0.0;
    std::size_t row_count = 0;
    std::size_t dropped_count = 0;
    std::string run_status = "failed";
    std::string failure_reason;
};

[[nodiscard]] std::filesystem::path default_metadata_path(
    const std::filesystem::path& metrics_path);
[[nodiscard]] RunMetadata collect_run_metadata(
    const RunnerOptions& options, BackendKind backend, int argc,
    const char* const* argv, const std::filesystem::path& metrics_path);
void write_run_metadata(
    const std::filesystem::path& path, const RunMetadata& metadata);

}  // namespace drone
