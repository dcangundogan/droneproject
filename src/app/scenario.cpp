#include "app/scenario.hpp"

#include "control/completion_gate.hpp"

#include <cmath>
#include <numeric>
#include <stdexcept>

namespace drone {

bool ScenarioRunner::valid_name(std::string_view name) noexcept {
    return name == "none" || name == "demo" || name == "patrol" ||
        name == "survey" || name == "orbit" || name == "showcase" ||
        name == "arrow_dance";
}

std::string_view ScenarioRunner::names() noexcept {
    return "none, demo, patrol, survey, orbit, showcase, arrow_dance";
}

ScenarioRunner::ScenarioRunner(ISwarmControl& simulation, std::string name, bool loop)
    : simulation_(simulation), name_(std::move(name)), loop_(loop) {
    if (!valid_name(name_)) throw std::invalid_argument("unknown scenario: " + name_);
    all_indices_.resize(simulation_.drone_count());
    std::iota(all_indices_.begin(), all_indices_.end(), std::size_t{0});
    build();
}

float ScenarioRunner::completion_tolerance() const noexcept {
    if (steps_.empty() || index_ >= steps_.size()) return 0.0F;
    const Step& step = steps_[index_];
    return step.gate == Gate::altitude
        ? step.altitude_tolerance
        : step.position_tolerance;
}

void ScenarioRunner::issue(const Step& step) {
    switch (step.action) {
    case Action::takeoff: simulation_.takeoff(all_indices_, step.z); break;
    case Action::land: simulation_.land(all_indices_); break;
    case Action::grid:
        simulation_.set_formation(all_indices_, FormationKind::grid); break;
    case Action::circle:
        simulation_.set_formation(all_indices_, FormationKind::circle, step.x); break;
    case Action::v:
        simulation_.set_formation(all_indices_, FormationKind::v); break;
    case Action::column:
        simulation_.set_formation(all_indices_, FormationKind::column); break;
    case Action::arrow:
        simulation_.set_formation(all_indices_, FormationKind::arrow); break;
    case Action::helix:
        simulation_.set_formation(all_indices_, FormationKind::helix); break;
    case Action::rings:
        simulation_.set_formation(all_indices_, FormationKind::rings); break;
    case Action::waypoint:
        simulation_.set_waypoint(all_indices_, step.x, step.y, step.z); break;
    }
}

void ScenarioRunner::tick() {
    if (finished_ || steps_.empty()) return;
    const Step& step = steps_[index_];
    const double now = simulation_.simulation_time();
    if (phase_ == Phase::idle) {
        issue(step);
        phase_ = Phase::pending;
        phase_time_ = now;
        return;
    }
    if (phase_ == Phase::pending) {
        if (now - phase_time_ < step.min_settle) return;
        phase_ = Phase::running;
        phase_time_ = now;
    }
    if (phase_ == Phase::running) {
        const bool reached = gate_reached(step);
        if (!reached && now - phase_time_ < step.timeout) return;
        if (reached) ++gated_steps_;
        phase_ = Phase::dwell;
        phase_time_ = now;
        return;
    }
    if (now - phase_time_ < step.dwell) return;
    ++index_;
    if (index_ >= steps_.size()) {
        if (loop_) index_ = 0;
        else {
            finished_ = true;
            completion_time_available_ = true;
            completion_time_ = now;
            return;
        }
    }
    phase_ = Phase::idle;
    phase_time_ = now;
}

bool ScenarioRunner::gate_satisfied() const {
    if (finished_ || steps_.empty() || index_ >= steps_.size()) return true;
    return gate_reached(steps_[index_]);
}

bool ScenarioRunner::gate_reached(const Step& step) const {
    CompletionGate gate;
    gate.kind = step.gate == Gate::altitude
        ? CompletionGateKind::altitude
        : (step.gate == Gate::transition
            ? CompletionGateKind::transition
            : CompletionGateKind::targets);
    gate.altitude = step.z;
    gate.position_tolerance = step.position_tolerance;
    gate.altitude_tolerance = step.altitude_tolerance;
    gate.include_unarmed = step.include_unarmed;
    return simulation_.completion(all_indices_, gate).reached;
}

void ScenarioRunner::build() {
    const auto takeoff = [this] {
        steps_.push_back({Action::takeoff, Gate::altitude, 0, 0, 8,
                          0, 1, 0.5, 1.5, 20, false});
    };
    const auto formation = [this](Action action) {
        steps_.push_back({action, Gate::transition, 0, 0, 0,
                          2.5F, 1, 1, 2, 35, false});
    };
    const auto waypoint = [this](float x, float y) {
        steps_.push_back({Action::waypoint, Gate::targets, x, y, 8,
                          3, 1.5F, 0.5, 1, 30, false});
    };
    if (name_ == "none") return;
    takeoff();
    if (name_ == "demo") {
        formation(Action::grid); waypoint(35, 35); formation(Action::circle);
        waypoint(-35, -35); formation(Action::v); waypoint(-35, 35);
        formation(Action::arrow); waypoint(35, -35); formation(Action::column);
        waypoint(0, 0); formation(Action::helix); formation(Action::rings);
        steps_.push_back({Action::land, Gate::altitude, 0, 0, 0.1F,
                          0, 0.6F, 0.5, 1, 20, true});
    } else if (name_ == "patrol") {
        formation(Action::grid); waypoint(-45, -45); waypoint(45, 45);
        waypoint(45, -45); waypoint(-45, 45); waypoint(0, 0);
    } else if (name_ == "survey") {
        formation(Action::arrow); waypoint(-40, -40); waypoint(40, -40);
        waypoint(40, 40); waypoint(-40, 40); waypoint(0, 0);
    } else if (name_ == "orbit") {
        steps_.push_back({Action::circle, Gate::transition, 12, 0, 0,
                          2.5F, 1, 1, 2, 35, false});
        constexpr float pi = 3.14159265358979323846F;
        for (int i = 0; i < 12; ++i) {
            const float angle = 2.0F * pi * static_cast<float>(i) / 12.0F;
            waypoint(28.0F * std::cos(angle), 28.0F * std::sin(angle));
        }
        waypoint(0, 0);
    } else if (name_ == "showcase") {
        formation(Action::grid); waypoint(35, 35); formation(Action::v);
        waypoint(-35, -35); formation(Action::arrow); waypoint(-35, 35);
        formation(Action::helix); waypoint(35, -35);
        steps_.push_back({Action::circle, Gate::transition, 22, 0, 0,
                          2.5F, 1, 1, 2, 35, false}); waypoint(0, 0);
    } else {
        formation(Action::arrow); waypoint(30, 0); waypoint(-30, 0);
        waypoint(0, 30); waypoint(0, -30); formation(Action::v);
        waypoint(30, 30); waypoint(-30, -30); waypoint(0, 0);
    }
}

}  // namespace drone
