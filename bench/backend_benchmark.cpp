#include "core/backend.hpp"
#include "core/benchmark_statistics.hpp"
#include "core/config.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

#ifdef DRONE_HAS_CUDA
#include <cuda_runtime_api.h>
#endif

#if defined(_WIN32)
#include <windows.h>
#endif

#if defined(_MSC_VER)
#include <intrin.h>
#elif defined(__i386__) || defined(__x86_64__)
#include <cpuid.h>
#endif

#ifndef DRONE_SOURCE_DIR
#define DRONE_SOURCE_DIR "unavailable"
#endif
#ifndef DRONE_COMPILER_ID
#define DRONE_COMPILER_ID "unavailable"
#endif
#ifndef DRONE_COMPILER_VERSION
#define DRONE_COMPILER_VERSION "unavailable"
#endif
#ifndef DRONE_CMAKE_VERSION
#define DRONE_CMAKE_VERSION "unavailable"
#endif
#ifndef DRONE_BUILD_PRESET
#define DRONE_BUILD_PRESET "unavailable"
#endif
#ifndef DRONE_BUILD_TYPE
#define DRONE_BUILD_TYPE "unavailable"
#endif
#ifndef DRONE_SYSTEM_NAME
#define DRONE_SYSTEM_NAME "unavailable"
#endif
#ifndef DRONE_SYSTEM_VERSION
#define DRONE_SYSTEM_VERSION "unavailable"
#endif

namespace {

constexpr std::string_view csv_schema_version = "p1-v1";
constexpr double simulated_seconds_per_sample = 0.02;

enum class Mode { backend, end_to_end };
enum class BackendSelection { cpu, gpu, all };
enum class SearchSelection { grid, all_pairs, all };

struct Options {
    Mode mode = Mode::backend;
    BackendSelection backend = BackendSelection::cpu;
    SearchSelection search = SearchSelection::grid;
    std::vector<std::size_t> drones{1000U};
    std::size_t samples = 100U;
    std::size_t warmup = 10U;
    std::size_t repeats = 3U;
    std::uint64_t seed = 42U;
    std::optional<std::filesystem::path> csv_path;
    std::optional<std::filesystem::path> metadata_path;
    bool show_help = false;
};

struct ResultRow {
    std::string mode;
    std::string backend;
    std::string search;
    std::size_t drones = 0U;
    std::uint64_t seed = 0U;
    std::string repeat;
    std::size_t samples = 0U;
    std::size_t warmup = 0U;
    std::optional<drone::benchmark::Statistics> statistics;
    std::string status;
};

[[nodiscard]] std::string usage() {
    return
        "Usage: swarm-benchmark [options]\n"
        "\n"
        "Measurement modes:\n"
        "  --mode backend|end-to-end   Simplified ISwarmBackend step or real Simulation::step()\n"
        "  --backend cpu|gpu|all       CUDA end-to-end is unavailable until P3\n"
        "  --search grid|all-pairs|all Neighbor-search implementation\n"
        "\n"
        "Workload and sampling:\n"
        "  --drones N[,N...]           Positive drone counts\n"
        "  --samples N                 Measured sequential samples per repeat (N > 0)\n"
        "  --warmup N                  Unmeasured warmup samples (N >= 0)\n"
        "  --repeats N                 Reconstructed in-process repeats (N > 0)\n"
        "  --seed N                    Backend workload seed (default 42)\n"
        "\n"
        "Output:\n"
        "  --csv PATH                  Versioned per-repeat and aggregate CSV\n"
        "  --metadata PATH             JSON sidecar (default: PATH.csv.metadata.json)\n"
        "  --help                      Show this help\n"
        "\n"
        "Each sample advances exactly 0.02 simulated seconds. Backend mode runs\n"
        "one simplified build-neighbors + control(0.02) + integrate(0.02) step;\n"
        "it is not equivalent to Simulation::step(). End-to-end CPU mode calls\n"
        "Simulation::step(), including five 0.004 s PhysicsEngine substeps.\n";
}

template <typename Unsigned>
[[nodiscard]] Unsigned parse_unsigned(std::string_view text, std::string_view option) {
    static_assert(std::is_unsigned_v<Unsigned>);
    if (text.empty() || text.front() == '-') {
        throw std::invalid_argument(std::string(option) + " requires an unsigned integer");
    }
    Unsigned value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size()) {
        throw std::invalid_argument(std::string(option) + " requires an unsigned integer");
    }
    return value;
}

[[nodiscard]] std::vector<std::size_t> parse_drones(std::string_view value) {
    std::vector<std::size_t> counts;
    std::size_t start = 0U;
    while (start <= value.size()) {
        const std::size_t comma = value.find(',', start);
        const std::string_view token = value.substr(
            start, comma == std::string_view::npos ? value.size() - start : comma - start);
        const auto count = parse_unsigned<std::size_t>(token, "--drones");
        if (count == 0U) throw std::invalid_argument("--drones values must be positive");
        counts.push_back(count);
        if (comma == std::string_view::npos) break;
        start = comma + 1U;
    }
    if (counts.empty()) throw std::invalid_argument("--drones requires at least one count");
    return counts;
}

[[nodiscard]] Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument(argv[index]);
        const auto value = [&](std::string_view name) -> std::string_view {
            if (index + 1 >= argc) {
                throw std::invalid_argument(std::string(name) + " requires a value");
            }
            return argv[++index];
        };
        if (argument == "--help" || argument == "-h") {
            options.show_help = true;
        } else if (argument == "--mode") {
            const auto selected = value(argument);
            if (selected == "backend") options.mode = Mode::backend;
            else if (selected == "end-to-end") options.mode = Mode::end_to_end;
            else throw std::invalid_argument("--mode must be backend or end-to-end");
        } else if (argument == "--backend") {
            const auto selected = value(argument);
            if (selected == "cpu") options.backend = BackendSelection::cpu;
            else if (selected == "gpu") options.backend = BackendSelection::gpu;
            else if (selected == "all") options.backend = BackendSelection::all;
            else throw std::invalid_argument("--backend must be cpu, gpu, or all");
        } else if (argument == "--search") {
            const auto selected = value(argument);
            if (selected == "grid") options.search = SearchSelection::grid;
            else if (selected == "all-pairs" || selected == "allpairs") {
                options.search = SearchSelection::all_pairs;
            } else if (selected == "all") options.search = SearchSelection::all;
            else throw std::invalid_argument("--search must be grid, all-pairs, or all");
        } else if (argument == "--all-pairs") {
            options.search = SearchSelection::all_pairs;
        } else if (argument == "--drones") {
            options.drones = parse_drones(value(argument));
        } else if (argument == "--samples") {
            options.samples = parse_unsigned<std::size_t>(value(argument), argument);
            if (options.samples == 0U) throw std::invalid_argument("--samples must be positive");
        } else if (argument == "--warmup") {
            options.warmup = parse_unsigned<std::size_t>(value(argument), argument);
        } else if (argument == "--repeats") {
            options.repeats = parse_unsigned<std::size_t>(value(argument), argument);
            if (options.repeats == 0U) throw std::invalid_argument("--repeats must be positive");
        } else if (argument == "--seed") {
            options.seed = parse_unsigned<std::uint64_t>(value(argument), argument);
        } else if (argument == "--csv") {
            options.csv_path = std::filesystem::path(value(argument));
        } else if (argument == "--metadata") {
            options.metadata_path = std::filesystem::path(value(argument));
        } else {
            throw std::invalid_argument("unknown option: " + std::string(argument));
        }
    }
    if (options.csv_path && !options.metadata_path) {
        options.metadata_path = std::filesystem::path(options.csv_path->string() + ".metadata.json");
    }
    return options;
}

[[nodiscard]] std::string_view mode_name(Mode mode) {
    return mode == Mode::backend ? "backend" : "end-to-end";
}

[[nodiscard]] std::string_view search_name(drone::NeighborSearch search) {
    return search == drone::NeighborSearch::spatial_grid ? "grid" : "all-pairs";
}

void backend_step(drone::ISwarmBackend& backend) {
    backend.build_neighbors();
    backend.compute_control(0.02F);
    backend.integrate(0.02F);
}

#ifdef DRONE_HAS_CUDA
void synchronize_cuda() {
    const cudaError_t result = cudaDeviceSynchronize();
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string("CUDA synchronize: ") + cudaGetErrorString(result));
    }
}
#endif

[[nodiscard]] std::vector<double> measure_backend_repeat(
    std::size_t count, drone::BackendKind kind, drone::NeighborSearch search,
    const Options& options
) {
    drone::SimulationConfig config;
    config.num_drones = count;
    config.benchmark_seed = options.seed;
    auto backend = drone::make_backend(kind, config, search);
    for (std::size_t index = 0U; index < options.warmup; ++index) backend_step(*backend);
#ifdef DRONE_HAS_CUDA
    if (kind == drone::BackendKind::cuda) synchronize_cuda();
#endif
    std::vector<double> samples;
    samples.reserve(options.samples);
    for (std::size_t index = 0U; index < options.samples; ++index) {
        const auto start = std::chrono::steady_clock::now();
        backend_step(*backend);
#ifdef DRONE_HAS_CUDA
        if (kind == drone::BackendKind::cuda) synchronize_cuda();
#endif
        const auto stop = std::chrono::steady_clock::now();
        samples.push_back(std::chrono::duration<double, std::milli>(stop - start).count());
    }
    return samples;
}

[[nodiscard]] std::vector<double> measure_end_to_end_repeat(
    std::size_t count, drone::NeighborSearch search, const Options& options
) {
    drone::Simulation simulation(count, search);
    simulation.takeoff(10.0F);
    for (std::size_t index = 0U; index < options.warmup; ++index) simulation.step();
    std::vector<double> samples;
    samples.reserve(options.samples);
    for (std::size_t index = 0U; index < options.samples; ++index) {
        const auto start = std::chrono::steady_clock::now();
        simulation.step();
        const auto stop = std::chrono::steady_clock::now();
        samples.push_back(std::chrono::duration<double, std::milli>(stop - start).count());
    }
    return samples;
}

void add_measurements(
    std::vector<ResultRow>& rows, const Options& options, std::size_t count,
    std::string_view backend, drone::NeighborSearch search
) {
    std::vector<double> aggregate_samples;
    aggregate_samples.reserve(options.samples * options.repeats);
    for (std::size_t repeat = 1U; repeat <= options.repeats; ++repeat) {
        std::vector<double> samples;
        if (options.mode == Mode::backend) {
            const auto kind = backend == "gpu"
                ? drone::BackendKind::cuda : drone::BackendKind::cpu_parallel;
            samples = measure_backend_repeat(count, kind, search, options);
        } else {
            samples = measure_end_to_end_repeat(count, search, options);
        }
        const auto statistics = drone::benchmark::summarize(
            samples, simulated_seconds_per_sample);
        rows.push_back(ResultRow{
            std::string(mode_name(options.mode)), std::string(backend),
            std::string(search_name(search)), count, options.seed,
            std::to_string(repeat), options.samples, options.warmup,
            statistics, "ok"});
        aggregate_samples.insert(
            aggregate_samples.end(), samples.begin(), samples.end());
    }
    rows.push_back(ResultRow{
        std::string(mode_name(options.mode)), std::string(backend),
        std::string(search_name(search)), count, options.seed, "aggregate",
        aggregate_samples.size(), options.warmup * options.repeats,
        drone::benchmark::summarize(aggregate_samples, simulated_seconds_per_sample),
        "ok"});
}

void add_unavailable(
    std::vector<ResultRow>& rows, const Options& options, std::size_t count,
    drone::NeighborSearch search
) {
    rows.push_back(ResultRow{
        std::string(mode_name(options.mode)), "gpu", std::string(search_name(search)),
        count, options.seed, "aggregate", 0U, 0U, std::nullopt, "not_available"});
}

void print_row(const ResultRow& row) {
    std::cout << std::left << std::setw(11) << row.mode
              << std::setw(5) << row.backend
              << std::setw(11) << row.search
              << std::right << std::setw(8) << row.drones << "  "
              << std::setw(9) << row.repeat << "  ";
    if (!row.statistics) {
        std::cout << row.status << '\n';
        return;
    }
    const auto& stats = *row.statistics;
    std::cout << std::fixed << std::setprecision(4)
              << "mean=" << stats.mean_ms << " ms "
              << "median=" << stats.median_ms << " ms "
              << "p95=" << stats.p95_ms << " ms "
              << "p99=" << stats.p99_ms << " ms "
              << "sd=" << stats.sample_stddev_ms << " ms "
              << "rtf=" << std::setprecision(2) << stats.rtf << '\n';
}

void write_csv(const std::filesystem::path& path, const std::vector<ResultRow>& rows) {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::trunc);
    if (!output) throw std::runtime_error("cannot open benchmark CSV: " + path.string());
    output << "schema_version,mode,backend,search,drones,seed,repeat,samples,warmup,"
              "simulated_seconds_per_sample,mean_ms,median_ms,p95_ms,p99_ms,"
              "stddev_ms,min_ms,max_ms,rtf,status\n";
    output << std::fixed << std::setprecision(9);
    for (const auto& row : rows) {
        output << csv_schema_version << ',' << row.mode << ',' << row.backend << ','
               << row.search << ',' << row.drones << ',' << row.seed << ','
               << row.repeat << ',' << row.samples << ',' << row.warmup << ','
               << simulated_seconds_per_sample << ',';
        if (row.statistics) {
            const auto& stats = *row.statistics;
            output << stats.mean_ms << ',' << stats.median_ms << ','
                   << stats.p95_ms << ',' << stats.p99_ms << ','
                   << stats.sample_stddev_ms << ',' << stats.min_ms << ','
                   << stats.max_ms << ',' << stats.rtf;
        } else {
            output << "unavailable,unavailable,unavailable,unavailable,unavailable,"
                      "unavailable,unavailable,unavailable";
        }
        output << ',' << row.status << '\n';
    }
}

[[nodiscard]] std::string trim(std::string value) {
    while (!value.empty() && (value.back() == '\n' || value.back() == '\r' ||
                              value.back() == ' ' || value.back() == '\t')) {
        value.pop_back();
    }
    return value;
}

[[nodiscard]] std::optional<std::string> capture_command(const std::string& command) {
#if defined(_WIN32)
    FILE* pipe = _popen(command.c_str(), "r");
#else
    FILE* pipe = popen(command.c_str(), "r");
#endif
    if (pipe == nullptr) return std::nullopt;
    std::array<char, 512> buffer{};
    std::string result;
    while (std::fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
        result += buffer.data();
    }
#if defined(_WIN32)
    const int status = _pclose(pipe);
#else
    const int status = pclose(pipe);
#endif
    if (status != 0) return std::nullopt;
    return trim(std::move(result));
}

[[nodiscard]] std::string json_escape(std::string_view value) {
    std::ostringstream output;
    for (const unsigned char character : value) {
        switch (character) {
        case '\\': output << "\\\\"; break;
        case '"': output << "\\\""; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (character < 0x20U) {
                output << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                       << static_cast<unsigned int>(character) << std::dec;
            } else {
                output << static_cast<char>(character);
            }
        }
    }
    return output.str();
}

[[nodiscard]] std::string cpu_model() {
    std::array<int, 4> registers{};
    unsigned int maximum = 0U;
#if defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64))
    __cpuid(registers.data(), static_cast<int>(0x80000000U));
    maximum = static_cast<unsigned int>(registers[0]);
#elif (defined(__i386__) || defined(__x86_64__)) && defined(__GNUC__)
    maximum = __get_cpuid_max(0x80000000U, nullptr);
#else
    return "unavailable";
#endif
    if (maximum < 0x80000004U) return "unavailable";
    std::array<char, 49> brand{};
    for (unsigned int leaf = 0U; leaf < 3U; ++leaf) {
#if defined(_MSC_VER) && (defined(_M_IX86) || defined(_M_X64))
        __cpuid(registers.data(), static_cast<int>(0x80000002U + leaf));
#else
        __get_cpuid(0x80000002U + leaf,
            reinterpret_cast<unsigned int*>(&registers[0]),
            reinterpret_cast<unsigned int*>(&registers[1]),
            reinterpret_cast<unsigned int*>(&registers[2]),
            reinterpret_cast<unsigned int*>(&registers[3]));
#endif
        std::memcpy(brand.data() + leaf * 16U, registers.data(), 16U);
    }
    std::string model = trim(brand.data());
    const auto first = model.find_first_not_of(' ');
    return first == std::string::npos ? "unavailable" : model.substr(first);
}

[[nodiscard]] std::string utc_timestamp() {
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
#if defined(_WIN32)
    if (gmtime_s(&utc, &now) != 0) return "unavailable";
#else
    if (gmtime_r(&now, &utc) == nullptr) return "unavailable";
#endif
    std::ostringstream output;
    output << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
    return output.str();
}

[[nodiscard]] std::string operating_system() {
#if defined(_WIN32)
    using RtlGetVersionFunction = LONG(WINAPI*)(OSVERSIONINFOW*);
    const HMODULE module = GetModuleHandleW(L"ntdll.dll");
    if (module == nullptr) return "unavailable";
    const FARPROC address = GetProcAddress(module, "RtlGetVersion");
    if (address == nullptr) return "unavailable";
    static_assert(sizeof(address) == sizeof(RtlGetVersionFunction));
    RtlGetVersionFunction rtl_get_version = nullptr;
    std::memcpy(&rtl_get_version, &address, sizeof(address));
    OSVERSIONINFOW version{};
    version.dwOSVersionInfoSize = sizeof(version);
    if (rtl_get_version(&version) != 0) return "unavailable";
    std::ostringstream output;
    output << "Windows " << version.dwMajorVersion << '.'
           << version.dwMinorVersion << '.' << version.dwBuildNumber;
    return output.str();
#else
    const std::string compiled = std::string(DRONE_SYSTEM_NAME) + " " + DRONE_SYSTEM_VERSION;
    return compiled == "unavailable unavailable" ? "unavailable" : compiled;
#endif
}

[[nodiscard]] std::string exact_command_line(int argc, char** argv) {
#if defined(_WIN32)
    if (const char* command = GetCommandLineA(); command != nullptr) return command;
#endif
    std::ostringstream output;
    for (int index = 0; index < argc; ++index) {
        if (index != 0) output << ' ';
        output << std::quoted(argv[index]);
    }
    return output.str();
}

[[nodiscard]] std::string cuda_toolkit_version() {
#ifdef DRONE_HAS_CUDA
    const int version = CUDART_VERSION;
    std::ostringstream output;
    output << version / 1000 << '.' << (version % 1000) / 10;
    return output.str();
#else
    return "unavailable";
#endif
}

[[nodiscard]] std::string cuda_driver_version() {
    const auto version = capture_command(
        "nvidia-smi --query-gpu=driver_version --format=csv,noheader");
    if (!version || version->empty()) return "unavailable";
    const std::size_t newline = version->find_first_of("\r\n");
    return version->substr(0U, newline);
}

[[nodiscard]] std::string gpu_model() {
#ifdef DRONE_HAS_CUDA
    int device = 0;
    cudaDeviceProp properties{};
    if (cudaGetDevice(&device) == cudaSuccess &&
        cudaGetDeviceProperties(&properties, device) == cudaSuccess) {
        return properties.name;
    }
#endif
    const auto model = capture_command(
        "nvidia-smi --query-gpu=name --format=csv,noheader");
    if (!model || model->empty()) return "unavailable";
    const std::size_t newline = model->find_first_of("\r\n");
    return model->substr(0U, newline);
}

void write_metadata(const std::filesystem::path& path, int argc, char** argv) {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::trunc);
    if (!output) throw std::runtime_error("cannot open metadata file: " + path.string());
    const std::string git_command = "git -C \"" + std::string(DRONE_SOURCE_DIR) + "\" ";
    const auto commit = capture_command(git_command + "rev-parse HEAD");
    const auto status = capture_command(git_command + "status --porcelain=v1 --untracked-files=normal");
    const unsigned int cores = std::thread::hardware_concurrency();
    const auto field = [&output](std::string_view name, std::string_view value, bool comma = true) {
        output << "  \"" << name << "\": \"" << json_escape(value) << "\"";
        if (comma) output << ',';
        output << '\n';
    };
    output << "{\n";
    field("schema_version", "p1-metadata-v1");
    field("utc_timestamp", utc_timestamp());
    field("git_commit", commit && !commit->empty() ? *commit : "unavailable");
    field("dirty_working_tree", status ? (status->empty() ? "false" : "true") : "unavailable");
    field("git_status_porcelain", status ? (status->empty() ? "clean" : *status) : "unavailable");
    field("os", operating_system());
    field("cpu_model", cpu_model());
    field("logical_core_count", cores == 0U ? "unavailable" : std::to_string(cores));
    field("gpu_model", gpu_model());
    field("cuda_toolkit_version", cuda_toolkit_version());
    field("cuda_driver_version", cuda_driver_version());
    field("compiler", std::string(DRONE_COMPILER_ID) + " " + DRONE_COMPILER_VERSION);
    field("cmake_version", DRONE_CMAKE_VERSION);
    field("build_preset", DRONE_BUILD_PRESET);
    field("build_type", DRONE_BUILD_TYPE);
    field("command_line", exact_command_line(argc, argv), false);
    output << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        if (options.show_help) {
            std::cout << usage();
            return 0;
        }
        if (options.mode == Mode::end_to_end && options.backend == BackendSelection::gpu) {
            throw std::invalid_argument(
                "CUDA end-to-end mode is not available until P3 establishes semantic parity; "
                "use --mode backend --backend gpu or --mode end-to-end --backend cpu");
        }
#ifndef DRONE_HAS_CUDA
        if (options.mode == Mode::backend && options.backend == BackendSelection::gpu) {
            throw std::invalid_argument(
                "CUDA backend requested, but this CPU-only build has DRONE_ENABLE_CUDA=OFF");
        }
#else
        if (options.mode == Mode::backend && options.backend == BackendSelection::gpu &&
            !drone::cuda_runtime_available()) {
            throw std::invalid_argument(
                "CUDA backend requested, but no CUDA-capable runtime device is available");
        }
#endif

        std::vector<drone::NeighborSearch> searches;
        if (options.search != SearchSelection::all_pairs) {
            searches.push_back(drone::NeighborSearch::spatial_grid);
        }
        if (options.search != SearchSelection::grid) {
            searches.push_back(drone::NeighborSearch::all_pairs);
        }
        std::vector<ResultRow> rows;
        for (const std::size_t count : options.drones) {
            for (const auto search : searches) {
                if (options.backend != BackendSelection::gpu) {
                    add_measurements(rows, options, count, "cpu", search);
                }
                if (options.backend != BackendSelection::cpu) {
                    if (options.mode == Mode::end_to_end) {
                        std::cerr << "CUDA end-to-end " << search_name(search)
                                  << " N=" << count << ": not_available until P3\n";
                        add_unavailable(rows, options, count, search);
                    } else {
#ifdef DRONE_HAS_CUDA
                        if (drone::cuda_runtime_available()) {
                            add_measurements(rows, options, count, "gpu", search);
                        } else {
                            std::cerr << "CUDA backend " << search_name(search)
                                      << " N=" << count << ": not_available (no runtime device)\n";
                            add_unavailable(rows, options, count, search);
                        }
#else
                        std::cerr << "CUDA backend " << search_name(search)
                                  << " N=" << count
                                  << ": not_available (CPU-only build)\n";
                        add_unavailable(rows, options, count, search);
#endif
                    }
                }
            }
        }

        std::cout << "schema=" << csv_schema_version
                  << " simulated_seconds_per_sample=" << simulated_seconds_per_sample
                  << " repeats=reconstructed-in-process\n";
        for (const auto& row : rows) print_row(row);
        if (options.csv_path) {
            write_csv(*options.csv_path, rows);
            std::cout << "CSV: " << options.csv_path->string() << '\n';
        }
        if (options.metadata_path) {
            write_metadata(*options.metadata_path, argc, argv);
            std::cout << "Metadata: " << options.metadata_path->string() << '\n';
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "swarm-benchmark: " << error.what() << "\n\n" << usage();
        return 2;
    }
}
