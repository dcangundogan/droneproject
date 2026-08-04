#include "core/backend.hpp"
#include "core/config.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <cuda_runtime_api.h>

namespace {

struct Statistics {
    double median_ms = 0.0;
    double p99_ms = 0.0;
};

struct ResultRow {
    std::size_t count = 0;
    std::string backend;
    std::string search;
    Statistics statistics;
};

void check_cuda(cudaError_t result, const char* operation) {
    if (result != cudaSuccess) {
        throw std::runtime_error(
            std::string(operation) + ": " + cudaGetErrorString(result)
        );
    }
}

Statistics summarize(std::vector<double> samples) {
    std::sort(samples.begin(), samples.end());
    const auto percentile = [&](double fraction) {
        const auto index = static_cast<std::size_t>(
            fraction * static_cast<double>(samples.size() - 1U)
        );
        return samples[index];
    };
    return {percentile(0.5), percentile(0.99)};
}

void step(drone::ISwarmBackend& backend) {
    backend.build_neighbors();
    backend.compute_control(0.02F);
    backend.integrate(0.02F);
}

Statistics benchmark_cpu(std::size_t count, drone::NeighborSearch search) {
    drone::SimulationConfig config;
    config.num_drones = count;
    auto backend = drone::make_backend(
        drone::BackendKind::cpu_parallel, config, search
    );
    for (std::size_t warmup = 0; warmup < 10U; ++warmup) step(*backend);
    std::vector<double> samples;
    samples.reserve(100U);
    for (std::size_t repeat = 0; repeat < 100U; ++repeat) {
        const auto start = std::chrono::steady_clock::now();
        step(*backend);
        const auto stop = std::chrono::steady_clock::now();
        samples.push_back(std::chrono::duration<double, std::milli>(
            stop - start
        ).count());
    }
    return summarize(std::move(samples));
}

Statistics benchmark_gpu(std::size_t count, drone::NeighborSearch search) {
    drone::SimulationConfig config;
    config.num_drones = count;
    auto backend = drone::make_backend(drone::BackendKind::cuda, config, search);
    for (std::size_t warmup = 0; warmup < 10U; ++warmup) step(*backend);
    check_cuda(cudaDeviceSynchronize(), "warmup synchronize");

    cudaEvent_t start = nullptr;
    cudaEvent_t stop = nullptr;
    check_cuda(cudaEventCreate(&start), "create start event");
    check_cuda(cudaEventCreate(&stop), "create stop event");
    std::vector<double> samples;
    samples.reserve(100U);
    for (std::size_t repeat = 0; repeat < 100U; ++repeat) {
        check_cuda(cudaEventRecord(start), "record start");
        step(*backend);
        check_cuda(cudaEventRecord(stop), "record stop");
        check_cuda(cudaEventSynchronize(stop), "synchronize stop");
        float milliseconds = 0.0F;
        check_cuda(cudaEventElapsedTime(&milliseconds, start, stop), "elapsed");
        samples.push_back(milliseconds);
    }
    cudaEventDestroy(start);
    cudaEventDestroy(stop);
    return summarize(std::move(samples));
}

void print_result(
    std::size_t count, std::string_view backend, std::string_view search,
    const Statistics& statistics
) {
    std::cout << std::setw(6) << count << "  "
              << std::setw(7) << backend << "  "
              << std::setw(9) << search << "  "
              << std::fixed << std::setprecision(4)
              << std::setw(9) << statistics.median_ms << "  "
              << std::setw(9) << statistics.p99_ms << '\n';
}

void write_csv(const std::filesystem::path& path, const std::vector<ResultRow>& rows) {
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream output(path, std::ios::trunc);
    if (!output) {
        throw std::runtime_error("cannot open benchmark CSV: " + path.string());
    }
    output << "drones,backend,search,median_ms,p99_ms\n";
    output << std::fixed << std::setprecision(6);
    for (const auto& row : rows) {
        output << row.count << ',' << row.backend << ',' << row.search << ','
               << row.statistics.median_ms << ',' << row.statistics.p99_ms << '\n';
    }
}

}  // namespace

int main(int argc, char** argv) {
    bool all_pairs_only = false;
    std::optional<std::filesystem::path> csv_path;
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument(argv[index]);
        if (argument == "--all-pairs") {
            all_pairs_only = true;
        } else if (argument == "--csv" && index + 1 < argc) {
            csv_path = std::filesystem::path(argv[++index]);
        } else {
            std::cerr << "usage: swarm-benchmark [--all-pairs] [--csv PATH]\n";
            return 2;
        }
    }
    if (!drone::cuda_runtime_available()) {
        std::cerr << "CUDA runtime/device unavailable\n";
        return 1;
    }
    cudaDeviceProp properties{};
    check_cuda(cudaGetDeviceProperties(&properties, 0), "device properties");
    std::cout << "GPU: " << properties.name << " (SM "
              << properties.major << '.' << properties.minor << ")\n";
    std::cout << "     N  backend     search  median_ms     p99_ms\n";
    std::vector<ResultRow> rows;

    const auto record = [&rows](
        std::size_t count, std::string_view backend, std::string_view search,
        const Statistics& statistics
    ) {
        print_result(count, backend, search, statistics);
        rows.push_back({count, std::string(backend), std::string(search), statistics});
    };

    for (const std::size_t count : {
             25U, 100U, 500U, 750U, 1000U, 1250U, 1500U, 2000U
        }) {
        if (!all_pairs_only) {
            const auto statistics = benchmark_cpu(count, drone::NeighborSearch::spatial_grid);
            record(count, "cpu", "grid", statistics);
        }
        const auto statistics = benchmark_cpu(count, drone::NeighborSearch::all_pairs);
        record(count, "cpu", "allpairs", statistics);
    }
    for (const std::size_t count : {
             100U, 500U, 750U, 1000U, 1250U, 1500U, 2000U, 5000U, 10000U
        }) {
        if (!all_pairs_only) {
            const auto statistics = benchmark_gpu(count, drone::NeighborSearch::spatial_grid);
            record(count, "gpu", "grid", statistics);
        }
        const auto statistics = benchmark_gpu(count, drone::NeighborSearch::all_pairs);
        record(count, "gpu", "allpairs", statistics);
    }
    if (csv_path) {
        write_csv(*csv_path, rows);
        std::cout << "CSV: " << csv_path->string() << '\n';
    }
    return 0;
}
