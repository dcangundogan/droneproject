#include "core/parity_gate.hpp"

#include <algorithm>
#include <cmath>

namespace drone::parity {

double position_rms_bound(double horizon) noexcept {
    const double growth =
        rms_intercept_metres + rms_slope_metres_per_second * horizon;
    return std::min(long_horizon_ceiling_metres, growth);
}

double position_max_bound(double horizon) noexcept {
    return std::min(
        long_horizon_ceiling_metres, 2.0 * position_rms_bound(horizon));
}

double pair_margin(double horizon) noexcept {
    return 2.0 * position_max_bound(horizon) + margin_guard_metres;
}

double sdf_margin(double horizon) noexcept {
    return position_max_bound(horizon) + margin_guard_metres;
}

bool within_margin(double value, double threshold, double margin) noexcept {
    // Inclusive: a value exactly on the guard boundary counts as inside, so
    // the 0.1 mm guard cannot be defeated by equality.
    return std::abs(value - threshold) <= margin;
}

namespace {

void accumulate_max(double& worst, double left, double right) noexcept {
    worst = std::max(worst, std::abs(static_cast<double>(left) -
                                     static_cast<double>(right)));
}

}  // namespace

ParityCheckpoint compare_states(
    double horizon, const SwarmState& reference,
    const SwarmState& candidate) noexcept {
    ParityCheckpoint checkpoint;
    checkpoint.horizon = horizon;
    const std::size_t count =
        std::min(reference.size(), candidate.size());
    if (reference.size() != candidate.size()) {
        // A size disagreement is a discrete disagreement, not a tolerance
        // question; record it and compare the common prefix for the report.
        ++checkpoint.lifecycle_mismatches;
    }

    double squared_sum = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double dx = static_cast<double>(reference.x[i]) -
            static_cast<double>(candidate.x[i]);
        const double dy = static_cast<double>(reference.y[i]) -
            static_cast<double>(candidate.y[i]);
        const double dz = static_cast<double>(reference.z[i]) -
            static_cast<double>(candidate.z[i]);
        const double squared = dx * dx + dy * dy + dz * dz;
        squared_sum += squared;
        checkpoint.position_max =
            std::max(checkpoint.position_max, std::sqrt(squared));

        accumulate_max(checkpoint.velocity_max, reference.vx[i], candidate.vx[i]);
        accumulate_max(checkpoint.velocity_max, reference.vy[i], candidate.vy[i]);
        accumulate_max(checkpoint.velocity_max, reference.vz[i], candidate.vz[i]);
        accumulate_max(
            checkpoint.target_max, reference.target_x[i], candidate.target_x[i]);
        accumulate_max(
            checkpoint.target_max, reference.target_y[i], candidate.target_y[i]);
        accumulate_max(
            checkpoint.target_max, reference.target_z[i], candidate.target_z[i]);
        accumulate_max(checkpoint.attitude_max, reference.roll[i], candidate.roll[i]);
        accumulate_max(checkpoint.attitude_max, reference.pitch[i], candidate.pitch[i]);
        accumulate_max(checkpoint.motor_max, reference.motor_0[i], candidate.motor_0[i]);
        accumulate_max(checkpoint.motor_max, reference.motor_1[i], candidate.motor_1[i]);
        accumulate_max(checkpoint.motor_max, reference.motor_2[i], candidate.motor_2[i]);
        accumulate_max(checkpoint.motor_max, reference.motor_3[i], candidate.motor_3[i]);
        accumulate_max(checkpoint.battery_max, reference.battery[i], candidate.battery[i]);

        if (reference.armed[i] != candidate.armed[i]) ++checkpoint.armed_mismatches;
        if (reference.crashed[i] != candidate.crashed[i]) {
            ++checkpoint.crashed_mismatches;
        }
    }
    if (count != 0U) {
        checkpoint.position_rms =
            std::sqrt(squared_sum / static_cast<double>(count));
    }
    return checkpoint;
}

void apply_guard_bands(
    const GuardGeometry& geometry, ParityCheckpoint& checkpoint) noexcept {
    const double pair = pair_margin(checkpoint.horizon);
    const double sdf = sdf_margin(checkpoint.horizon);
    checkpoint.crash_pair_within_margin = geometry.closest_gap_to_crash <= pair;
    checkpoint.obstacle_sdf_within_margin =
        geometry.closest_abs_obstacle_sdf <= sdf;
    checkpoint.warning_pair_within_margin =
        geometry.closest_gap_to_warning <= pair;
    checkpoint.separation_exact_within_margin =
        geometry.closest_gap_to_exact_separation <= pair;
}

std::size_t discrete_mismatch_count(
    const ParityCheckpoint& checkpoint) noexcept {
    return checkpoint.armed_mismatches + checkpoint.crashed_mismatches +
        checkpoint.lifecycle_mismatches + checkpoint.telemetry_count_mismatches;
}

bool continuous_bounds_met(const ParityCheckpoint& checkpoint) noexcept {
    return checkpoint.position_rms <= position_rms_bound(checkpoint.horizon) &&
        checkpoint.position_max <= position_max_bound(checkpoint.horizon) &&
        checkpoint.velocity_max <= velocity_bound_metres_per_second &&
        checkpoint.target_max <= target_bound_metres &&
        checkpoint.attitude_max <= attitude_bound_radians &&
        checkpoint.motor_max <= motor_bound &&
        checkpoint.battery_max <= battery_bound_percentage_points &&
        checkpoint.telemetry_centre_max <= telemetry_centre_bound_metres &&
        checkpoint.telemetry_speed_max <=
            telemetry_speed_bound_metres_per_second &&
        checkpoint.telemetry_composed_max <= telemetry_composed_bound_metres;
}

ParityOutcome ParityLedger::classify(
    const ParityCheckpoint& checkpoint) noexcept {
    ++total_;

    // A crash guard entered at any earlier checkpoint poisons the rest of the
    // trajectory, so latch before deciding this one.
    if (checkpoint.crash_pair_within_margin ||
        checkpoint.obstacle_sdf_within_margin) {
        crash_latched_ = true;
    }

    ParityOutcome result = ParityOutcome::pass;
    if (discrete_mismatch_count(checkpoint) != 0U ||
        !continuous_bounds_met(checkpoint)) {
        // Discrete disagreement fails even inside a guard band; the band
        // explains a coincidental match, never a genuine difference.
        result = ParityOutcome::fail;
    } else if (crash_latched_ || checkpoint.warning_pair_within_margin ||
               checkpoint.separation_exact_within_margin) {
        result = ParityOutcome::threshold_ambiguous;
    } else {
        ++admissible_;
    }

    if (result == ParityOutcome::fail ||
        (result == ParityOutcome::threshold_ambiguous &&
         worst_ == ParityOutcome::pass)) {
        worst_ = result;
    }
    return result;
}

const char* outcome_name(ParityOutcome outcome) noexcept {
    switch (outcome) {
    case ParityOutcome::pass: return "pass";
    case ParityOutcome::threshold_ambiguous: return "threshold_ambiguous";
    case ParityOutcome::fail: return "fail";
    }
    return "fail";
}

}  // namespace drone::parity
