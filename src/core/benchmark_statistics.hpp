#pragma once

#include <cstddef>
#include <span>

namespace drone::benchmark {

struct Statistics {
    std::size_t sample_count = 0U;
    double mean_ms = 0.0;
    double median_ms = 0.0;
    double p95_ms = 0.0;
    double p99_ms = 0.0;
    double sample_stddev_ms = 0.0;
    double min_ms = 0.0;
    double max_ms = 0.0;
    double rtf = 0.0;
};

// R-7 / linear-interpolation percentile: h=(n-1)p, interpolated between the
// surrounding zero-based order statistics. This is also NumPy's default
// "linear" method.
[[nodiscard]] double percentile(std::span<const double> sorted_samples, double p);

// Samples are wall-clock milliseconds. RTF is total simulated seconds divided
// by total measured wall seconds.
[[nodiscard]] Statistics summarize(
    std::span<const double> samples_ms,
    double simulated_seconds_per_sample
);

[[nodiscard]] double real_time_factor(
    double simulated_seconds, double wall_seconds
);

}  // namespace drone::benchmark
