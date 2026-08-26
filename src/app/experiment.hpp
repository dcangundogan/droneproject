#pragma once

#include "core/backend.hpp"

#include <cstdint>

namespace drone {

[[nodiscard]] double tick_seconds_for(BackendKind backend) noexcept;
[[nodiscard]] std::uint64_t tick_count_for_duration(
    double duration, double tick_seconds);

}  // namespace drone
