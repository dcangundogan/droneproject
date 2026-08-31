#include "app/run_metadata.hpp"

#include "control/metrics_recorder.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <picojson.h>

#if defined(DRONE_HAS_CUDA)
#include <cuda_runtime_api.h>
#endif

#ifndef DRONE_SOURCE_DIR
#define DRONE_SOURCE_DIR "."
#endif
#ifndef DRONE_COMPILER_ID
#define DRONE_COMPILER_ID "unknown"
#endif
#ifndef DRONE_COMPILER_VERSION
#define DRONE_COMPILER_VERSION "unknown"
#endif
#ifndef DRONE_CMAKE_VERSION
#define DRONE_CMAKE_VERSION "unknown"
#endif
#ifndef DRONE_BUILD_PRESET
#define DRONE_BUILD_PRESET "unknown"
#endif
#ifndef DRONE_BUILD_TYPE
#define DRONE_BUILD_TYPE "unknown"
#endif
#ifndef DRONE_SYSTEM_NAME
#define DRONE_SYSTEM_NAME "unknown"
#endif
#ifndef DRONE_SYSTEM_VERSION
#define DRONE_SYSTEM_VERSION "unknown"
#endif

namespace drone {
namespace {

std::string trim(std::string value) {
    while (!value.empty() &&
           (value.back() == '\r' || value.back() == '\n' || value.back() == ' ')) {
        value.pop_back();
    }
    return value;
}

std::string run_command(const std::string& command) {
#if defined(_WIN32)
    FILE* pipe = _popen(command.c_str(), "r");
#else
    FILE* pipe = popen(command.c_str(), "r");
#endif
    if (pipe == nullptr) return "unavailable";
    std::string output;
    std::array<char, 512> buffer{};
    while (std::fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
        output.append(buffer.data());
    }
#if defined(_WIN32)
    const int result = _pclose(pipe);
#else
    const int result = pclose(pipe);
#endif
    return result == 0 ? trim(std::move(output)) : "unavailable";
}

std::string utc_now() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t value = std::chrono::system_clock::to_time_t(now);
    std::tm utc{};
#if defined(_WIN32)
    gmtime_s(&utc, &value);
#else
    gmtime_r(&value, &utc);
#endif
    std::ostringstream stream;
    stream << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
    return stream.str();
}

std::string command_line(int argc, const char* const* argv) {
    std::string result;
    for (int index = 0; index < argc; ++index) {
        if (index != 0) result.push_back(' ');
        const std::string_view argument(argv[index]);
        const bool quote = argument.find_first_of(" \t\"") != std::string_view::npos;
        if (quote) result.push_back('"');
        for (const char character : argument) {
            if (character == '"') result.push_back('\\');
            result.push_back(character);
        }
        if (quote) result.push_back('"');
    }
    return result;
}

std::string cpu_model() {
#if defined(_WIN32)
    char* value = nullptr;
    std::size_t length = 0;
    if (_dupenv_s(&value, &length, "PROCESSOR_IDENTIFIER") != 0 || value == nullptr) {
        return "unavailable";
    }
    const std::string result(value);
    std::free(value);
    return result;
#else
    if (const char* value = std::getenv("PROCESSOR_IDENTIFIER")) return value;
    return "unavailable";
#endif
}

void collect_cuda(RunMetadata& metadata) {
#if defined(DRONE_HAS_CUDA)
    int runtime = 0;
    int driver = 0;
    int device = 0;
    cudaDeviceProp properties{};
    if (cudaRuntimeGetVersion(&runtime) == cudaSuccess) {
        metadata.cuda_toolkit = std::to_string(runtime);
    }
    if (cudaDriverGetVersion(&driver) == cudaSuccess) {
        metadata.cuda_driver = std::to_string(driver);
    }
    if (cudaGetDevice(&device) == cudaSuccess &&
        cudaGetDeviceProperties(&properties, device) == cudaSuccess) {
        metadata.gpu_model = properties.name;
    }
#else
    (void)metadata;
#endif
}

}  // namespace

std::filesystem::path default_metadata_path(
    const std::filesystem::path& metrics_path) {
    return std::filesystem::path(metrics_path.string() + ".metadata.json");
}

RunMetadata collect_run_metadata(
    const RunnerOptions& options, BackendKind backend, int argc,
    const char* const* argv, const std::filesystem::path& metrics_path) {
    RunMetadata result;
    result.command_line = command_line(argc, argv);
    result.utc_start = utc_now();
    const std::string source = std::string("\"") + DRONE_SOURCE_DIR + "\"";
#if defined(_WIN32)
    constexpr std::string_view discard_stderr = " 2>nul";
#else
    constexpr std::string_view discard_stderr = " 2>/dev/null";
#endif
    result.git_commit = run_command(
        "git -C " + source + " rev-parse HEAD" + std::string(discard_stderr));
    result.git_status = run_command(
        "git -C " + source + " status --short --untracked-files=all" +
        std::string(discard_stderr));
    if (result.git_status.empty()) result.git_status = "clean";
    result.os = std::string(DRONE_SYSTEM_NAME) + " " + DRONE_SYSTEM_VERSION;
    result.cpu_model = cpu_model();
    result.logical_core_count = std::max(1U, std::thread::hardware_concurrency());
    result.compiler = std::string(DRONE_COMPILER_ID) + " " + DRONE_COMPILER_VERSION;
    result.cmake_version = DRONE_CMAKE_VERSION;
    result.preset = DRONE_BUILD_PRESET;
    result.build_type = DRONE_BUILD_TYPE;
    result.raw_csv_path = metrics_path;
    result.backend = backend == BackendKind::cuda ? "cuda" : "cpu";
    result.neighbor_search = options.neighbor_search == NeighborSearch::spatial_grid
        ? "grid" : "all-pairs";
    result.controller = controller_ablation_name(options.controller);
    if (options.formation_spacing > 0.0F) {
        std::ostringstream spacing;
        spacing << std::setprecision(std::numeric_limits<float>::max_digits10)
                << options.formation_spacing;
        result.formation_spacing = spacing.str();
    }
    result.drone_count = options.drones;
    result.scenario = options.scenario;
    result.scenario_loop = options.scenario_loop;
    result.seed = options.seed;
    result.sim_duration = options.duration;
    result.metrics_period = options.metrics_period;
    collect_cuda(result);
    return result;
}

void write_run_metadata(
    const std::filesystem::path& path, const RunMetadata& metadata) {
    picojson::object configuration;
    configuration["backend"] = picojson::value(metadata.backend);
    configuration["neighbor_search"] = picojson::value(metadata.neighbor_search);
    configuration["controller"] = picojson::value(metadata.controller);
    configuration["formation_spacing"] = picojson::value(metadata.formation_spacing);
    configuration["drone_count"] = picojson::value(static_cast<double>(metadata.drone_count));
    configuration["scenario"] = picojson::value(metadata.scenario);
    configuration["scenario_loop"] = picojson::value(metadata.scenario_loop);
    configuration["seed"] = picojson::value(std::to_string(metadata.seed));
    configuration["sim_duration"] = picojson::value(metadata.sim_duration);
    configuration["metrics_period"] = picojson::value(metadata.metrics_period);

    picojson::object root;
    root["schema"] = picojson::value("p2-metadata-v1");
    root["run_id"] = picojson::value(metadata.run_id);
    root["command_line"] = picojson::value(metadata.command_line);
    root["configuration"] = picojson::value(configuration);
    root["utc_start"] = picojson::value(metadata.utc_start);
    root["git_commit"] = picojson::value(metadata.git_commit);
    root["git_status"] = picojson::value(metadata.git_status);
    root["os"] = picojson::value(metadata.os);
    root["cpu_model"] = picojson::value(metadata.cpu_model);
    root["logical_core_count"] = picojson::value(
        static_cast<double>(metadata.logical_core_count));
    root["gpu_model"] = picojson::value(metadata.gpu_model);
    root["cuda_toolkit"] = picojson::value(metadata.cuda_toolkit);
    root["cuda_driver"] = picojson::value(metadata.cuda_driver);
    root["compiler"] = picojson::value(metadata.compiler);
    root["cmake_version"] = picojson::value(metadata.cmake_version);
    root["preset"] = picojson::value(metadata.preset);
    root["build_type"] = picojson::value(metadata.build_type);
    root["raw_csv_path"] = picojson::value(metadata.raw_csv_path.generic_string());
    root["raw_csv_schema"] = picojson::value(std::string(MetricsRecorder::schema_version));
    root["final_simulated_time"] = picojson::value(metadata.final_simulated_time);
    root["row_count"] = picojson::value(static_cast<double>(metadata.row_count));
    root["dropped_count"] = picojson::value(static_cast<double>(metadata.dropped_count));
    root["run_status"] = picojson::value(metadata.run_status);
    root["failure_reason"] = picojson::value(metadata.failure_reason);

    std::ofstream output(path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!output) throw std::runtime_error("could not open run metadata: " + path.string());
    output << picojson::value(root).serialize(true) << '\n';
    output.flush();
    if (!output) throw std::runtime_error("could not write run metadata: " + path.string());
}

}  // namespace drone
