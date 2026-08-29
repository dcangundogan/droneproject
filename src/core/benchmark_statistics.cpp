#include "core/benchmark_statistics.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace drone::benchmark {

double percentile(std::span<const double> sorted_samples, double p) {
    if (sorted_samples.empty()) {
        throw std::invalid_argument("percentile requires at least one sample");
    }
    if (p < 0.0 || p > 1.0) {
        throw std::invalid_argument("percentile probability must be in [0, 1]");
    }
    const double h = static_cast<double>(sorted_samples.size() - 1U) * p;
    const auto lower = static_cast<std::size_t>(std::floor(h));
    const auto upper = static_cast<std::size_t>(std::ceil(h));
    const double fraction = h - static_cast<double>(lower);
    return sorted_samples[lower] +
        fraction * (sorted_samples[upper] - sorted_samples[lower]);
}

double real_time_factor(double simulated_seconds, double wall_seconds) {
    if (simulated_seconds < 0.0) {
        throw std::invalid_argument("simulated seconds cannot be negative");
    }
    if (wall_seconds <= 0.0) {
        throw std::invalid_argument("wall seconds must be positive");
    }
    return simulated_seconds / wall_seconds;
}

Statistics summarize(
    std::span<const double> samples_ms,
    double simulated_seconds_per_sample
) {
    if (samples_ms.empty()) {
        throw std::invalid_argument("statistics require at least one sample");
    }
    if (simulated_seconds_per_sample <= 0.0) {
        throw std::invalid_argument(
            "simulated seconds per sample must be positive");
    }
    std::vector<double> sorted(samples_ms.begin(), samples_ms.end());
    std::sort(sorted.begin(), sorted.end());
    const double total_ms = std::accumulate(
        samples_ms.begin(), samples_ms.end(), 0.0);
    const double mean = total_ms / static_cast<double>(samples_ms.size());
    double squared_deviations = 0.0;
    for (const double sample : samples_ms) {
        const double deviation = sample - mean;
        squared_deviations += deviation * deviation;
    }
    const double stddev = samples_ms.size() > 1U
        ? std::sqrt(squared_deviations /
            static_cast<double>(samples_ms.size() - 1U))
        : 0.0;
    return Statistics{
        samples_ms.size(),
        mean,
        percentile(sorted, 0.5),
        percentile(sorted, 0.95),
        percentile(sorted, 0.99),
        stddev,
        sorted.front(),
        sorted.back(),
        real_time_factor(
            simulated_seconds_per_sample *
                static_cast<double>(samples_ms.size()),
            total_ms / 1000.0),
    };
}

}  // namespace drone::benchmark
