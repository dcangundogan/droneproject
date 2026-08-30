#pragma once

#include "core/state.hpp"

#include <cstddef>
#include <limits>

namespace drone::parity {

// P3 numeric acceptance, fixed by docs/cuda-parity-architecture.md before any
// parity result was observed. Nothing here may be relaxed after seeing a
// measurement, and no command-line option may override it. A failed or
// ambiguous gate produces NO-GO; it never justifies a wider bound.

// Position trajectory bounds. H is total simulated seconds since the identical
// initialized state and does not reset at commands or formation transitions.
//
//   B_rms(H) = min(0.050, 0.001 + 0.0008 * H)
//   B_inf(H) = min(0.050, 2 * B_rms(H))
//
// B_inf saturates at H = 30 s and B_rms at H = 61.25 s. Beyond 61.25 s the two
// coincide, so the maximum-error bound is the binding constraint: the
// long-horizon gate is a 5 cm per-drone ceiling, not a 5 cm RMS ceiling.
inline constexpr double rms_intercept_metres = 0.001;
inline constexpr double rms_slope_metres_per_second = 0.0008;
inline constexpr double long_horizon_ceiling_metres = 0.050;

// Added to every guard band so equality and rounding at the boundary are not
// accepted as being outside it.
inline constexpr double margin_guard_metres = 0.0001;

// Thresholds whose discrete outputs are guarded. The crash trigger is the
// legacy 0.3 m centre-to-centre distance in src/sim/crash.cpp; the separation
// values mirror OperationsMonitor.
inline constexpr double crash_pair_distance_metres = 0.3;
inline constexpr double separation_warning_distance_metres = 2.0;
inline constexpr double separation_exact_distance_metres = 8.0;

// Fixed per-field gates from the architecture record's tolerance table.
inline constexpr double velocity_bound_metres_per_second = 0.05;
inline constexpr double target_bound_metres = 0.05;
inline constexpr double attitude_bound_radians = 0.005;
inline constexpr double motor_bound = 0.002;
inline constexpr double battery_bound_percentage_points = 0.001;
inline constexpr double telemetry_centre_bound_metres = 0.05;
inline constexpr double telemetry_speed_bound_metres_per_second = 0.05;
inline constexpr double telemetry_composed_bound_metres = 0.10;

// Growth-forecast guard from the horizon and early-stop plan.
inline constexpr double forecast_epsilon_metres = 1.0e-9;

[[nodiscard]] double position_rms_bound(double horizon) noexcept;
[[nodiscard]] double position_max_bound(double horizon) noexcept;

// Conservative uncertainty half-widths around a guarded threshold.
//
//   M_pair(H) = 2 * B_inf(H) + 0.0001   (triangle inequality, two endpoints)
//   M_sdf(H)  =     B_inf(H) + 0.0001   (1-Lipschitz obstacle distance)
[[nodiscard]] double pair_margin(double horizon) noexcept;
[[nodiscard]] double sdf_margin(double horizon) noexcept;

// True when `value` sits inside the guard band around `threshold`, i.e. close
// enough that an equal discrete result could still be coincidence.
[[nodiscard]] bool within_margin(
    double value, double threshold, double margin) noexcept;

enum class ParityOutcome { pass, threshold_ambiguous, fail };

// One sampled comparison of a strict CPU reference against CUDA.
struct ParityCheckpoint {
    double horizon = 0.0;

    // Continuous divergence, each the maximum over drones unless named RMS.
    double position_rms = 0.0;
    double position_max = 0.0;
    double velocity_max = 0.0;
    double target_max = 0.0;
    double attitude_max = 0.0;
    double motor_max = 0.0;
    double battery_max = 0.0;
    double telemetry_centre_max = 0.0;
    double telemetry_speed_max = 0.0;
    double telemetry_composed_max = 0.0;

    // Discrete disagreement counts. Any nonzero value is a failure, inside a
    // guard band or not: an equal-byte requirement has no tolerance.
    std::size_t armed_mismatches = 0;
    std::size_t crashed_mismatches = 0;
    std::size_t lifecycle_mismatches = 0;
    std::size_t telemetry_count_mismatches = 0;

    // Guard-band coverage measured on the CPU reference state.
    bool crash_pair_within_margin = false;
    bool obstacle_sdf_within_margin = false;
    bool warning_pair_within_margin = false;
    bool separation_exact_within_margin = false;
};

// Fills every continuous and discrete field by comparing two synchronized
// states sampled at the same control tick. RMS is accumulated in double even
// though the states are float, so the bound is not limited by the accumulator.
[[nodiscard]] ParityCheckpoint compare_states(
    double horizon, const SwarmState& reference,
    const SwarmState& candidate) noexcept;

// Geometry of the reference state near each guarded threshold, measured by the
// caller because it owns the obstacle set. Each value is the smallest distance
// found between the state and that threshold, so a small value means some pair
// or surface sits close enough for an equal discrete result to be coincidence.
struct GuardGeometry {
    double closest_gap_to_crash = std::numeric_limits<double>::infinity();
    double closest_abs_obstacle_sdf = std::numeric_limits<double>::infinity();
    double closest_gap_to_warning = std::numeric_limits<double>::infinity();
    double closest_gap_to_exact_separation =
        std::numeric_limits<double>::infinity();
};

void apply_guard_bands(
    const GuardGeometry& geometry, ParityCheckpoint& checkpoint) noexcept;

[[nodiscard]] std::size_t discrete_mismatch_count(
    const ParityCheckpoint& checkpoint) noexcept;
[[nodiscard]] bool continuous_bounds_met(
    const ParityCheckpoint& checkpoint) noexcept;

// Accumulates the outcome across a trajectory's checkpoints in order.
//
// A crash-guard entry is irreversible: because a near-boundary difference could
// change the crash set and cascade, that checkpoint and every later one in the
// same trajectory are inadmissible as crash evidence. The separation guards do
// not latch, since their quantities are recomputed from scratch each sample.
class ParityLedger {
public:
    ParityOutcome classify(const ParityCheckpoint& checkpoint) noexcept;

    [[nodiscard]] bool crash_ambiguity_latched() const noexcept {
        return crash_latched_;
    }
    [[nodiscard]] ParityOutcome outcome() const noexcept { return worst_; }
    [[nodiscard]] std::size_t admissible_checkpoints() const noexcept {
        return admissible_;
    }
    [[nodiscard]] std::size_t total_checkpoints() const noexcept {
        return total_;
    }

private:
    bool crash_latched_ = false;
    ParityOutcome worst_ = ParityOutcome::pass;
    std::size_t admissible_ = 0;
    std::size_t total_ = 0;
};

[[nodiscard]] const char* outcome_name(ParityOutcome outcome) noexcept;

}  // namespace drone::parity
