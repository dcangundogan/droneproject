#pragma once

#include "core/backend.hpp"

#include <cstdint>
#include <cstddef>
#include <string_view>

namespace drone {

[[nodiscard]] double tick_seconds_for(BackendKind backend) noexcept;
[[nodiscard]] std::uint64_t tick_count_for_duration(
    double duration, double tick_seconds);
[[nodiscard]] constexpr bool experiment_duration_reached(
    std::uint64_t tick_target, std::uint64_t completed_ticks) noexcept {
    return tick_target == 0U || completed_ticks == tick_target;
}
[[nodiscard]] constexpr std::string_view experiment_failure_reason(
    bool duration_reached, std::size_t dropped_rows,
    std::string_view metrics_error, std::string_view backend_error) noexcept {
    if (!duration_reached) return "interrupted";
    if (dropped_rows != 0U) return "metrics_rows_dropped";
    if (!metrics_error.empty()) return "metrics_writer_error";
    if (!backend_error.empty()) return "backend_readback_error";
    return {};
}

}  // namespace drone
