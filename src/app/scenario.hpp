#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "sim/control_surface.hpp"

namespace drone {

class ScenarioRunner {
public:
    ScenarioRunner(ISwarmControl& simulation, std::string name, bool loop = true);
    void tick();
    [[nodiscard]] bool finished() const noexcept { return finished_; }
    [[nodiscard]] std::size_t step_index() const noexcept { return index_; }
    [[nodiscard]] std::size_t step_count() const noexcept { return steps_.size(); }
    [[nodiscard]] bool looping() const noexcept { return loop_; }
    [[nodiscard]] float completion_tolerance() const noexcept;
    // Whether the current step's own completion gate is satisfied right now.
    // The recorder uses this instead of inferring progress from a formation
    // error, which is the wrong quantity for an altitude or transition gate.
    [[nodiscard]] bool gate_satisfied() const;
    // Steps that advanced because their gate was reached rather than because
    // their timeout expired. A mission that ran the clock out on every step is
    // not a mission that succeeded.
    [[nodiscard]] std::size_t gated_steps() const noexcept { return gated_steps_; }
    [[nodiscard]] bool completion_time_available() const noexcept {
        return completion_time_available_;
    }
    [[nodiscard]] double completion_time() const noexcept {
        return completion_time_;
    }
    [[nodiscard]] static bool valid_name(std::string_view name) noexcept;
    [[nodiscard]] static std::string_view names() noexcept;

private:
    enum class Action { takeoff, land, grid, circle, v, column, arrow, helix, rings, waypoint };
    enum class Gate { altitude, targets, transition };
    enum class Phase { idle, pending, running, dwell };
    struct Step {
        Action action;
        Gate gate;
        float x = 0;
        float y = 0;
        float z = 0;
        float position_tolerance = 2.5F;
        float altitude_tolerance = 1.0F;
        double min_settle = 0.5;
        double dwell = 1.0;
        double timeout = 30.0;
        bool include_unarmed = false;
    };
    void build();
    void issue(const Step& step);
    [[nodiscard]] bool gate_reached(const Step& step) const;

    ISwarmControl& simulation_;
    std::string name_;
    bool loop_;
    std::vector<Step> steps_;
    std::vector<std::size_t> all_indices_;
    std::size_t index_ = 0;
    std::size_t gated_steps_ = 0;
    Phase phase_ = Phase::idle;
    double phase_time_ = 0.0;
    double completion_time_ = 0.0;
    bool finished_ = false;
    bool completion_time_available_ = false;
};

}  // namespace drone
