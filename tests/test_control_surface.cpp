#include "control/command_center.hpp"
#include "sim/control_surface.hpp"
#include "sim/simulation.hpp"
#include "sim/simulation_backend.hpp"

#include <array>
#include <cstddef>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>

namespace {

enum class CallKind {
    takeoff,
    land,
    hold,
    waypoint,
    altitude,
    speed,
    formation,
    return_home,
};

struct Call {
    CallKind kind{};
    std::vector<std::size_t> indices;
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float value = 0.0F;
    drone::FormationKind formation = drone::FormationKind::grid;
};

class RecordingControl final : public drone::ISwarmControl {
public:
    [[nodiscard]] std::size_t drone_count() const noexcept override { return 3; }

    void takeoff(std::span<const std::size_t> ids, float altitude) override {
        record(CallKind::takeoff, ids, 0.0F, 0.0F, 0.0F, altitude);
    }
    void land(std::span<const std::size_t> ids) override {
        record(CallKind::land, ids);
    }
    void hold_position(std::span<const std::size_t> ids) override {
        record(CallKind::hold, ids);
    }
    void set_waypoint(
        std::span<const std::size_t> ids, float x, float y, float z) override {
        record(CallKind::waypoint, ids, x, y, z);
    }
    void set_altitude(
        std::span<const std::size_t> ids, float altitude) override {
        record(CallKind::altitude, ids, 0.0F, 0.0F, 0.0F, altitude);
    }
    void set_speed_limit(
        std::span<const std::size_t> ids, float speed) override {
        record(CallKind::speed, ids, 0.0F, 0.0F, 0.0F, speed);
    }
    void return_home(std::span<const std::size_t> ids) override {
        record(CallKind::return_home, ids);
    }
    void set_formation(
        std::span<const std::size_t> ids, drone::FormationKind formation,
        float parameter) override {
        Call call;
        call.kind = CallKind::formation;
        call.indices.assign(ids.begin(), ids.end());
        call.value = parameter;
        call.formation = formation;
        calls.push_back(std::move(call));
    }

    [[nodiscard]] drone::CompletionResult completion(
        std::span<const std::size_t> ids,
        const drone::CompletionGate&) override {
        completion_indices.assign(ids.begin(), ids.end());
        ++completion_count;
        return {.reached = true, .saw_active = true};
    }
    [[nodiscard]] drone::TransitionPhase transition_phase() const noexcept override {
        return drone::TransitionPhase::none;
    }
    [[nodiscard]] double simulation_time() const noexcept override { return 0.0; }

    std::vector<Call> calls;
    std::vector<std::size_t> completion_indices;
    std::size_t completion_count = 0;

private:
    void record(
        CallKind kind, std::span<const std::size_t> ids,
        float x = 0.0F, float y = 0.0F, float z = 0.0F,
        float value = 0.0F) {
        calls.push_back({
            kind, std::vector<std::size_t>{ids.begin(), ids.end()},
            x, y, z, value, drone::FormationKind::grid});
    }
};

}  // namespace

template <typename Surface>
concept HasStateView = requires(Surface& surface) {
    surface.state();
};

template <typename Surface>
concept HasDeviceStateView = requires(Surface& surface) {
    surface.device_state();
};

static_assert(std::is_abstract_v<drone::ISwarmControl>);
static_assert(std::is_abstract_v<drone::ISimulationBackend>);
static_assert(!HasStateView<drone::ISwarmControl>);
static_assert(!HasDeviceStateView<drone::ISwarmControl>);

TEST_CASE("command center dispatches every command through ISwarmControl",
          "[control_surface][p3]") {
    RecordingControl control;
    drone::CommandCenter center;
    const std::array<std::size_t, 3> selection{2, 0, 2};
    const drone::CommandTarget selected{drone::CommandTargetKind::selection};
    const std::array requests{
        drone::CommandRequest{drone::CommandType::takeoff, selected, {.value = 8.0F}},
        drone::CommandRequest{drone::CommandType::land, selected, {}},
        drone::CommandRequest{drone::CommandType::hold, selected, {}},
        drone::CommandRequest{drone::CommandType::move_to, selected,
                              {.x = 1.0F, .y = 2.0F, .z = 3.0F}},
        drone::CommandRequest{drone::CommandType::set_altitude, selected,
                              {.value = 4.0F}},
        drone::CommandRequest{drone::CommandType::set_speed, selected,
                              {.value = 5.0F}},
        drone::CommandRequest{drone::CommandType::formation_grid, selected,
                              {.value = 6.0F}},
        drone::CommandRequest{drone::CommandType::formation_circle, selected,
                              {.value = 7.0F}},
        drone::CommandRequest{drone::CommandType::formation_v, selected,
                              {.value = 8.0F}},
        drone::CommandRequest{drone::CommandType::formation_column, selected,
                              {.value = 9.0F}},
        drone::CommandRequest{drone::CommandType::formation_arrow, selected,
                              {.value = 10.0F}},
        drone::CommandRequest{drone::CommandType::formation_helix, selected,
                              {.value = 11.0F}},
        drone::CommandRequest{drone::CommandType::formation_rings, selected,
                              {.value = 12.0F}},
        drone::CommandRequest{drone::CommandType::return_home, selected, {}},
    };
    REQUIRE(center.issue_sequence(
        requests, selection, control.drone_count(), 0.0).has_value());

    for (std::size_t tick = 0; tick < requests.size() * 2U; ++tick) {
        center.tick(control, static_cast<double>(tick) * 0.02);
    }

    REQUIRE(control.calls.size() == requests.size());
    const std::vector<std::size_t> expected_indices{0, 2};
    for (const auto& call : control.calls) REQUIRE(call.indices == expected_indices);
    REQUIRE(control.calls[0].kind == CallKind::takeoff);
    REQUIRE(control.calls[0].value == 8.0F);
    REQUIRE(control.calls[1].kind == CallKind::land);
    REQUIRE(control.calls[2].kind == CallKind::hold);
    REQUIRE(control.calls[3].kind == CallKind::waypoint);
    REQUIRE(control.calls[3].x == 1.0F);
    REQUIRE(control.calls[3].y == 2.0F);
    REQUIRE(control.calls[3].z == 3.0F);
    REQUIRE(control.calls[4].kind == CallKind::altitude);
    REQUIRE(control.calls[4].value == 4.0F);
    REQUIRE(control.calls[5].kind == CallKind::speed);
    REQUIRE(control.calls[5].value == 5.0F);
    const std::array formations{
        drone::FormationKind::grid, drone::FormationKind::circle,
        drone::FormationKind::v, drone::FormationKind::column,
        drone::FormationKind::arrow, drone::FormationKind::helix,
        drone::FormationKind::rings};
    for (std::size_t index = 0; index < formations.size(); ++index) {
        const auto& call = control.calls[6U + index];
        REQUIRE(call.kind == CallKind::formation);
        REQUIRE(call.formation == formations[index]);
        REQUIRE(call.value == static_cast<float>(6U + index));
    }
    REQUIRE(control.calls.back().kind == CallKind::return_home);
    REQUIRE(control.completion_count == requests.size());
    REQUIRE(control.completion_indices == expected_indices);
}

TEST_CASE("Simulation preserves CPU shorthand and gates CUDA by build capability",
          "[control_surface][p3]") {
    REQUIRE_NOTHROW(drone::Simulation(1, drone::BackendKind::cpu_parallel));
#ifdef DRONE_HAS_CUDA_SIMULATION
    REQUIRE_NOTHROW(drone::Simulation(1, drone::BackendKind::cuda));
#else
    REQUIRE_THROWS_WITH(
        drone::Simulation(1, drone::BackendKind::cuda),
        "full-model CUDA simulation backend is not available until P3 Task 3");
#endif
}
