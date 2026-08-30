#pragma once

#include "core/parity_gate.hpp"
#include "core/state.hpp"
#include "sim/obstacles.hpp"

#include <span>

namespace drone {

// Measures how close the reference state sits to each guarded threshold, for
// the P3 threshold-margin rule. Shared by the acceptance writer and the tests
// so the two cannot drift: an earlier duplicated copy measured the exactness
// guard against the wrong quantity.
//
// The guards are deliberately not symmetric, because the telemetry they
// protect is not:
//
//   * crash and separation-warning counts are per-pair predicates, so any
//     eligible pair near the threshold makes the discrete result coincidental;
//   * `minimum_separation_exact` depends only on the closest eligible pair, so
//     only that pair's distance to the 8 m search limit can make it flip.
//
// Crashed drones are excluded, matching OperationsMonitor and crash detection.
[[nodiscard]] parity::GuardGeometry measure_guard_geometry(
    const SwarmState& state, std::span<const Obstacle> obstacles) noexcept;

}  // namespace drone
