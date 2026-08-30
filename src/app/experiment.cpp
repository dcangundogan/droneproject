#include "app/experiment.hpp"

#include <cmath>
#include <stdexcept>

namespace drone {

double tick_seconds_for(BackendKind) noexcept {
    // Both backends run the same end-to-end model on one 0.020 s control tick
    // of five 0.004 s physics substeps. The historical 0.004 s CUDA cadence
    // belongs to the P1 simplified backend benchmark, which times itself.
    return 0.02;
}

std::uint64_t tick_count_for_duration(double duration, double tick_seconds) {
    if (!std::isfinite(duration) || duration < 0.0 ||
        !std::isfinite(tick_seconds) || tick_seconds <= 0.0) {
        throw std::invalid_argument("duration and tick size must be finite and nonnegative");
    }
    if (duration == 0.0) return 0;
    const double ticks = std::round(duration / tick_seconds);
    // UINT64_MAX rounds up to 2^64 when converted to double, so compare
    // against the exactly representable exclusive upper bound instead.
    constexpr double uint64_exclusive_upper_bound = 18446744073709551616.0;
    if (ticks < 1.0 ||
        ticks >= uint64_exclusive_upper_bound ||
        std::abs(duration - ticks * tick_seconds) > 1.0e-9) {
        throw std::invalid_argument("simulated duration must be a whole fixed tick");
    }
    return static_cast<std::uint64_t>(ticks);
}

}  // namespace drone
