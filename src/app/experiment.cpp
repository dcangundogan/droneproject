#include "app/experiment.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace drone {

double tick_seconds_for(BackendKind backend) noexcept {
    return backend == BackendKind::cuda ? 0.004 : 0.02;
}

std::uint64_t tick_count_for_duration(double duration, double tick_seconds) {
    if (!std::isfinite(duration) || duration < 0.0 ||
        !std::isfinite(tick_seconds) || tick_seconds <= 0.0) {
        throw std::invalid_argument("duration and tick size must be finite and nonnegative");
    }
    if (duration == 0.0) return 0;
    const double ticks = std::round(duration / tick_seconds);
    if (ticks < 1.0 ||
        ticks > static_cast<double>(std::numeric_limits<std::uint64_t>::max()) ||
        std::abs(duration - ticks * tick_seconds) > 1.0e-9) {
        throw std::invalid_argument("simulated duration must be a whole fixed tick");
    }
    return static_cast<std::uint64_t>(ticks);
}

}  // namespace drone
