#include "core/parity_gate.hpp"

#include <string>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using drone::parity::ParityCheckpoint;
using drone::parity::ParityLedger;
using drone::parity::ParityOutcome;

namespace {

// A checkpoint that is comfortably inside every bound and outside every guard
// band, so each test can perturb exactly one thing.
ParityCheckpoint clean_checkpoint(double horizon) {
    ParityCheckpoint checkpoint;
    checkpoint.horizon = horizon;
    return checkpoint;
}

}  // namespace

TEST_CASE("P3 parity gate bounds match the precommitted formulas",
          "[p3][parity gate]") {
    // B_rms(H) = min(0.050, 0.001 + 0.0008 H); B_inf(H) = min(0.050, 2 B_rms).
    REQUIRE(drone::parity::position_rms_bound(0.0) == Catch::Approx(0.001));
    REQUIRE(drone::parity::position_max_bound(0.0) == Catch::Approx(0.002));

    REQUIRE(drone::parity::position_rms_bound(0.02) == Catch::Approx(0.001016));
    REQUIRE(drone::parity::position_max_bound(0.02) == Catch::Approx(0.002032));

    REQUIRE(drone::parity::position_rms_bound(1.0) == Catch::Approx(0.0018));
    REQUIRE(drone::parity::position_max_bound(1.0) == Catch::Approx(0.0036));

    REQUIRE(drone::parity::position_rms_bound(10.0) == Catch::Approx(0.009));
    REQUIRE(drone::parity::position_max_bound(10.0) == Catch::Approx(0.018));

    // B_inf saturates at H = 30 s, well before B_rms does.
    REQUIRE(drone::parity::position_rms_bound(30.0) == Catch::Approx(0.025));
    REQUIRE(drone::parity::position_max_bound(30.0) == Catch::Approx(0.050));

    REQUIRE(drone::parity::position_rms_bound(60.0) == Catch::Approx(0.049));
    REQUIRE(drone::parity::position_max_bound(60.0) == Catch::Approx(0.050));

    // 61.25 s is exactly where B_rms reaches the ceiling.
    REQUIRE(drone::parity::position_rms_bound(61.25) == Catch::Approx(0.050));
    REQUIRE(drone::parity::position_max_bound(61.25) == Catch::Approx(0.050));
}

TEST_CASE("P3 parity gate long-horizon constraint is the per-drone maximum",
          "[p3][parity gate]") {
    // Past 61.25 s the two bounds coincide. Because maximum error is always at
    // least the RMS, satisfying the maximum bound implies satisfying the RMS
    // bound: the binding constraint is a 5 cm per-drone ceiling.
    for (const double horizon : {61.25, 100.0, 600.0}) {
        REQUIRE(drone::parity::position_max_bound(horizon) ==
                drone::parity::position_rms_bound(horizon));
        REQUIRE(drone::parity::position_max_bound(horizon) ==
                Catch::Approx(0.050));
    }
    // Below the crossover the RMS bound is strictly tighter, so both bind.
    REQUIRE(drone::parity::position_rms_bound(10.0) <
            drone::parity::position_max_bound(10.0));
}

TEST_CASE("P3 parity gate margins follow the two-endpoint and Lipschitz derivations",
          "[p3][parity gate][threshold]") {
    // M_pair = 2 B_inf + 0.0001 ; M_sdf = B_inf + 0.0001
    REQUIRE(drone::parity::pair_margin(0.0) == Catch::Approx(0.0041));
    REQUIRE(drone::parity::sdf_margin(0.0) == Catch::Approx(0.0021));

    REQUIRE(drone::parity::pair_margin(0.02) == Catch::Approx(0.0041640));
    REQUIRE(drone::parity::sdf_margin(0.02) == Catch::Approx(0.0021320));

    REQUIRE(drone::parity::pair_margin(1.0) == Catch::Approx(0.0073));
    REQUIRE(drone::parity::sdf_margin(1.0) == Catch::Approx(0.0037));

    REQUIRE(drone::parity::pair_margin(10.0) == Catch::Approx(0.0361));
    REQUIRE(drone::parity::sdf_margin(10.0) == Catch::Approx(0.0181));

    REQUIRE(drone::parity::pair_margin(60.0) == Catch::Approx(0.1001));
    REQUIRE(drone::parity::sdf_margin(60.0) == Catch::Approx(0.0501));

    REQUIRE(drone::parity::pair_margin(61.25) == Catch::Approx(0.1001));
    REQUIRE(drone::parity::sdf_margin(61.25) == Catch::Approx(0.0501));
}

TEST_CASE("P3 parity gate guard band classifies outside, inside, and the edge",
          "[p3][parity gate][threshold]") {
    const double margin = drone::parity::pair_margin(10.0);  // 0.0361
    const double threshold = drone::parity::crash_pair_distance_metres;

    REQUIRE_FALSE(drone::parity::within_margin(
        threshold + margin + 1.0e-6, threshold, margin));
    REQUIRE(drone::parity::within_margin(
        threshold + margin - 1.0e-6, threshold, margin));
    REQUIRE(drone::parity::within_margin(threshold, threshold, margin));

    // A distance exactly equal to the margin counts as inside, so equality at
    // the edge is never accepted as evidence. Asserted with binary-exact
    // values: `threshold + margin - threshold` does not reproduce `margin` for
    // arbitrary decimals, so the edge is not testable through that expression.
    REQUIRE(drone::parity::within_margin(0.5, 0.0, 0.5));
    REQUIRE(drone::parity::within_margin(-0.5, 0.0, 0.5));
    REQUIRE_FALSE(drone::parity::within_margin(0.75, 0.0, 0.5));

    // The same rule covers the obstacle surface and both separation guards.
    REQUIRE(drone::parity::within_margin(
        0.0, 0.0, drone::parity::sdf_margin(1.0)));
    REQUIRE_FALSE(drone::parity::within_margin(
        drone::parity::separation_warning_distance_metres + 0.5,
        drone::parity::separation_warning_distance_metres,
        drone::parity::pair_margin(1.0)));
    REQUIRE(drone::parity::within_margin(
        drone::parity::separation_exact_distance_metres,
        drone::parity::separation_exact_distance_metres,
        drone::parity::pair_margin(1.0)));
}

TEST_CASE("P3 parity gate fails a discrete mismatch inside a guard band",
          "[p3][parity gate][threshold]") {
    ParityLedger ledger;
    auto checkpoint = clean_checkpoint(1.0);
    checkpoint.crash_pair_within_margin = true;
    checkpoint.crashed_mismatches = 1;
    REQUIRE(ledger.classify(checkpoint) == ParityOutcome::fail);
    REQUIRE(ledger.outcome() == ParityOutcome::fail);

    ParityLedger armed_ledger;
    auto armed = clean_checkpoint(1.0);
    armed.armed_mismatches = 1;
    REQUIRE(armed_ledger.classify(armed) == ParityOutcome::fail);

    ParityLedger counts_ledger;
    auto counts = clean_checkpoint(1.0);
    counts.warning_pair_within_margin = true;
    counts.telemetry_count_mismatches = 1;
    REQUIRE(counts_ledger.classify(counts) == ParityOutcome::fail);
}

TEST_CASE("P3 parity gate marks equal bytes inside a band ambiguous",
          "[p3][parity gate][threshold]") {
    ParityLedger warning;
    auto warned = clean_checkpoint(1.0);
    warned.warning_pair_within_margin = true;
    REQUIRE(warning.classify(warned) == ParityOutcome::threshold_ambiguous);
    REQUIRE(warning.admissible_checkpoints() == 0);

    // The separation guards do not latch: a later clean checkpoint passes.
    REQUIRE(warning.classify(clean_checkpoint(2.0)) == ParityOutcome::pass);
    REQUIRE(warning.admissible_checkpoints() == 1);
    REQUIRE_FALSE(warning.crash_ambiguity_latched());
    // The trajectory as a whole is still ambiguous, not a pass.
    REQUIRE(warning.outcome() == ParityOutcome::threshold_ambiguous);

    ParityLedger exactness;
    auto flagged = clean_checkpoint(1.0);
    flagged.separation_exact_within_margin = true;
    REQUIRE(exactness.classify(flagged) == ParityOutcome::threshold_ambiguous);
    REQUIRE(exactness.classify(clean_checkpoint(2.0)) == ParityOutcome::pass);
}

TEST_CASE("P3 parity gate latches crash ambiguity through later checkpoints",
          "[p3][parity gate][threshold]") {
    ParityLedger pair_ledger;
    REQUIRE(pair_ledger.classify(clean_checkpoint(0.5)) == ParityOutcome::pass);

    auto entering = clean_checkpoint(1.0);
    entering.crash_pair_within_margin = true;
    REQUIRE(pair_ledger.classify(entering) ==
            ParityOutcome::threshold_ambiguous);
    REQUIRE(pair_ledger.crash_ambiguity_latched());

    // Leaving the band does not restore admissibility: the crash set may have
    // already diverged irreversibly.
    REQUIRE(pair_ledger.classify(clean_checkpoint(2.0)) ==
            ParityOutcome::threshold_ambiguous);
    REQUIRE(pair_ledger.classify(clean_checkpoint(10.0)) ==
            ParityOutcome::threshold_ambiguous);
    REQUIRE(pair_ledger.admissible_checkpoints() == 1);
    REQUIRE(pair_ledger.total_checkpoints() == 4);
    REQUIRE(pair_ledger.outcome() == ParityOutcome::threshold_ambiguous);

    // Obstacle-surface ambiguity latches identically.
    ParityLedger sdf_ledger;
    auto penetrating = clean_checkpoint(1.0);
    penetrating.obstacle_sdf_within_margin = true;
    REQUIRE(sdf_ledger.classify(penetrating) ==
            ParityOutcome::threshold_ambiguous);
    REQUIRE(sdf_ledger.classify(clean_checkpoint(5.0)) ==
            ParityOutcome::threshold_ambiguous);
}

TEST_CASE("P3 parity gate enforces continuous bounds field by field",
          "[p3][parity gate]") {
    auto at_bound = clean_checkpoint(10.0);
    at_bound.position_rms = 0.009;
    at_bound.position_max = 0.018;
    at_bound.velocity_max = 0.05;
    at_bound.target_max = 0.05;
    at_bound.attitude_max = 0.005;
    at_bound.motor_max = 0.002;
    at_bound.battery_max = 0.001;
    at_bound.telemetry_centre_max = 0.05;
    at_bound.telemetry_speed_max = 0.05;
    at_bound.telemetry_composed_max = 0.10;
    REQUIRE(drone::parity::continuous_bounds_met(at_bound));

    const auto exceeds = [](auto member, double value) {
        auto checkpoint = clean_checkpoint(10.0);
        checkpoint.*member = value;
        return !drone::parity::continuous_bounds_met(checkpoint);
    };
    REQUIRE(exceeds(&ParityCheckpoint::position_rms, 0.0091));
    REQUIRE(exceeds(&ParityCheckpoint::position_max, 0.0181));
    REQUIRE(exceeds(&ParityCheckpoint::velocity_max, 0.0501));
    REQUIRE(exceeds(&ParityCheckpoint::target_max, 0.0501));
    REQUIRE(exceeds(&ParityCheckpoint::attitude_max, 0.0051));
    REQUIRE(exceeds(&ParityCheckpoint::motor_max, 0.0021));
    REQUIRE(exceeds(&ParityCheckpoint::battery_max, 0.0011));
    REQUIRE(exceeds(&ParityCheckpoint::telemetry_centre_max, 0.0501));
    REQUIRE(exceeds(&ParityCheckpoint::telemetry_speed_max, 0.0501));
    REQUIRE(exceeds(&ParityCheckpoint::telemetry_composed_max, 0.1001));
}

TEST_CASE("P3 parity gate ranks a fail above a later ambiguity",
          "[p3][parity gate]") {
    ParityLedger ledger;
    auto broken = clean_checkpoint(1.0);
    broken.position_max = 1.0;
    REQUIRE(ledger.classify(broken) == ParityOutcome::fail);
    REQUIRE(ledger.classify(clean_checkpoint(2.0)) == ParityOutcome::pass);
    REQUIRE(ledger.outcome() == ParityOutcome::fail);

    REQUIRE(std::string(drone::parity::outcome_name(ParityOutcome::pass)) ==
            "pass");
    REQUIRE(std::string(drone::parity::outcome_name(
        ParityOutcome::threshold_ambiguous)) == "threshold_ambiguous");
    REQUIRE(std::string(drone::parity::outcome_name(ParityOutcome::fail)) ==
            "fail");
}
