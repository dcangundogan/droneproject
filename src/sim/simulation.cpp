#include "sim/simulation.hpp"

#ifdef DRONE_HAS_CUDA_SIMULATION
#include "cuda/simulation_backend_cuda.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace drone {
namespace {

SimulationConfig make_config(
    std::size_t count, ControllerAblation ablation) {
    SimulationConfig config;
    config.num_drones = count;
    apply_controller_ablation(config, ablation);
    return config;
}

class SplitMix64 {
public:
    explicit SplitMix64(std::uint64_t seed) : state_(seed) {}

    std::uint64_t next() noexcept {
        std::uint64_t value = (state_ += 0x9e3779b97f4a7c15ULL);
        value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
        value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
        return value ^ (value >> 31U);
    }

    float uniform(float low, float high) noexcept {
        constexpr double inverse = 1.0 / 9007199254740992.0;
        const double unit = static_cast<double>(next() >> 11U) * inverse;
        return low + static_cast<float>(unit) * (high - low);
    }

private:
    std::uint64_t state_;
};

}  // namespace

Simulation::Simulation(
    std::size_t count, NeighborSearch neighbor_search, std::uint64_t seed,
    ControllerAblation ablation)
    : config_(make_config(count, ablation)), seed_(seed), physics_(config_),
      controller_(config_, neighbor_search), neighbor_search_(neighbor_search),
      crash_grid_(
          count,
          std::max(config_.avoidance_radius, config_.collision_radius * 2.0F)
      ) {
    offset_x_.resize(count);
    offset_y_.resize(count);
    offset_z_.resize(count);
    phase2_x_.resize(count);
    phase2_y_.resize(count);
    phase2_z_.resize(count);
    final_x_.resize(count);
    final_y_.resize(count);
    final_z_.resize(count);
    transition_layer_.resize(count);
    crash_candidate_.resize(count);
    cruise_altitudes_.resize(count);
    speed_limit_.resize(count);
    home_x_.resize(count);
    home_y_.resize(count);
    home_z_.resize(count);
    reset();
}

Simulation::Simulation(
    std::size_t count, BackendKind backend,
    NeighborSearch neighbor_search, std::uint64_t seed,
    ControllerAblation ablation)
    : Simulation(count, neighbor_search, seed, ablation) {
    if (backend == BackendKind::cuda) {
#ifdef DRONE_HAS_CUDA_SIMULATION
        backend_kind_ = backend;
        simulation_backend_ = make_cuda_simulation_backend(
            config_, neighbor_search_);
        simulation_backend_->reset(state());
#else
        throw std::logic_error(
            "full-model CUDA simulation backend is not available until P3 Task 3");
#endif
    }
}

void Simulation::use_legacy_linear_motor_command() {
    if (simulation_backend_ != nullptr) {
        throw std::logic_error(
            "the legacy motor command is only available on the CPU simulation");
    }
    config_.legacy_linear_motor_command = true;
    physics_.set_legacy_linear_motor_command(true);
}

CompletionResult Simulation::completion(
    std::span<const std::size_t> indices, const CompletionGate& gate) {
    if (simulation_backend_ != nullptr) {
        return simulation_backend_->completion(
            indices, gate, transition_phase_ != TransitionPhase::none);
    }
    return completion_reached(
        state(), indices, gate, transition_phase_ != TransitionPhase::none);
}

SwarmState Simulation::synchronized_state() const {
    if (simulation_backend_ != nullptr) {
        return simulation_backend_->synchronized_state();
    }
    return state();
}

void Simulation::begin_state_readback() {
    if (simulation_backend_ != nullptr) simulation_backend_->begin_state_readback();
}

bool Simulation::state_readback_ready() const noexcept {
    return simulation_backend_ != nullptr
        ? simulation_backend_->state_readback_ready() : true;
}

const SwarmState& Simulation::finish_state_readback() {
    return simulation_backend_ != nullptr
        ? simulation_backend_->finish_state_readback() : state();
}

const SwarmState* Simulation::latest_snapshot() const noexcept {
    return simulation_backend_ != nullptr
        ? simulation_backend_->latest_snapshot() : &state();
}

SwarmState& Simulation::synchronized_control_state() {
    if (simulation_backend_ != nullptr) {
        physics_.state() = simulation_backend_->synchronized_state();
    }
    return physics_.state();
}

void Simulation::publish_control_updates() {
    if (simulation_backend_ == nullptr) return;
    ControlUpdate update;
    update.state = &physics_.state();
    update.speed_limits = speed_limit_;
    update.phase2_x = phase2_x_;
    update.phase2_y = phase2_y_;
    update.phase2_z = phase2_z_;
    update.final_x = final_x_;
    update.final_y = final_y_;
    update.final_z = final_z_;
    update.transition_layers = transition_layer_;
    update.transition_indices = transition_indices_;
    update.layer_z = layer_z_;
    update.obstacles = obstacles_;
    update.transition_phase = transition_phase_;
    update.generations = control_generations_;
    simulation_backend_->apply_control_updates(update);
}

void Simulation::reset() {
    physics_.reset(config_.num_drones);
    auto& state = physics_.state();
    std::vector<float> spawn_x(config_.num_drones);
    std::vector<float> spawn_y(config_.num_drones);
    const auto columns = static_cast<std::size_t>(
        std::ceil(std::sqrt(static_cast<float>(config_.num_drones)))
    );
    std::size_t placed = 0;
    std::size_t grid_columns = columns;
    while (placed < config_.num_drones) {
        for (std::size_t i = 0; i < grid_columns * grid_columns &&
             placed < config_.num_drones; ++i) {
            const std::size_t row = i / grid_columns;
            const std::size_t column = i % grid_columns;
            const float x = (static_cast<float>(column) -
                static_cast<float>(grid_columns) / 2.0F) * 6.0F;
            const float y = (static_cast<float>(row) -
                static_cast<float>(grid_columns) / 2.0F) * 6.0F;
            bool duplicate = false;
            for (std::size_t prior = 0; prior < placed; ++prior) {
                duplicate = duplicate ||
                    (spawn_x[prior] == x && spawn_y[prior] == y);
            }
            if (duplicate || spawn_blocked(x, y)) {
                continue;
            }
            spawn_x[placed] = x;
            spawn_y[placed] = y;
            ++placed;
        }
        grid_columns += 2;
    }

    if (seed_ == 42U) {
        state.x = StateBuffer<float>(spawn_x.begin(), spawn_x.end());
        state.y = StateBuffer<float>(spawn_y.begin(), spawn_y.end());
    } else {
        std::vector<std::size_t> slots(config_.num_drones);
        std::iota(slots.begin(), slots.end(), std::size_t{0});
        SplitMix64 random(seed_);
        for (std::size_t remaining = slots.size(); remaining > 1; --remaining) {
            const std::size_t selected =
                static_cast<std::size_t>(random.next() % remaining);
            std::swap(slots[remaining - 1], slots[selected]);
        }
        for (std::size_t i = 0; i < config_.num_drones; ++i) {
            const std::size_t slot = slots[i];
            float x = spawn_x[slot];
            float y = spawn_y[slot];
            for (int attempt = 0; attempt < 64; ++attempt) {
                const float candidate_x = spawn_x[slot] + random.uniform(-0.2F, 0.2F);
                const float candidate_y = spawn_y[slot] + random.uniform(-0.2F, 0.2F);
                if (!spawn_blocked(candidate_x, candidate_y)) {
                    x = candidate_x;
                    y = candidate_y;
                    break;
                }
            }
            state.x[i] = x;
            state.y[i] = y;
        }
    }

    formation_center_x_ = 0.0F;
    formation_center_y_ = 0.0F;
    formation_center_z_ = 0.0F;
    for (std::size_t i = 0; i < config_.num_drones; ++i) {
        state.z[i] = 0.1F;
        state.target_x[i] = state.x[i];
        state.target_y[i] = state.y[i];
        state.target_z[i] = state.z[i];
        formation_center_x_ += state.x[i];
        formation_center_y_ += state.y[i];
        formation_center_z_ += state.z[i];
    }
    const float inverse_count = 1.0F / static_cast<float>(config_.num_drones);
    formation_center_x_ *= inverse_count;
    formation_center_y_ *= inverse_count;
    formation_center_z_ *= inverse_count;
    for (std::size_t i = 0; i < config_.num_drones; ++i) {
        offset_x_[i] = state.x[i] - formation_center_x_;
        offset_y_[i] = state.y[i] - formation_center_y_;
        offset_z_[i] = 0.0F;
        cruise_altitudes_[i] = state.z[i];
        speed_limit_[i] = config_.max_velocity_xy;
        home_x_[i] = state.x[i];
        home_y_[i] = state.y[i];
        home_z_[i] = state.z[i];
    }
    transition_phase_ = TransitionPhase::none;
    transition_indices_.clear();
    time_ = 0.0F;
    if (simulation_backend_ != nullptr) {
        simulation_backend_->reset(state);
    }
}

void Simulation::takeoff(float altitude) {
    auto& state = synchronized_control_state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.armed[i] = state.crashed[i] == 0U ? 1U : 0U;
        state.target_z[i] = altitude;
        cruise_altitudes_[i] = altitude;
    }
    cruise_altitude_ = altitude;
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::land() {
    transition_phase_ = TransitionPhase::none;
    auto& state = synchronized_control_state();
    for (std::size_t i = 0; i < state.size(); ++i) {
        if (state.crashed[i] == 0U) state.target_z[i] = 0.1F;
        cruise_altitudes_[i] = 0.1F;
    }
    cruise_altitude_ = 0.1F;
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::set_waypoint(float x, float y, float z) {
    transition_phase_ = TransitionPhase::none;
    auto& state = synchronized_control_state();
    float center_x = 0.0F;
    float center_y = 0.0F;
    for (std::size_t i = 0; i < state.size(); ++i) {
        center_x += state.x[i];
        center_y += state.y[i];
    }
    center_x /= static_cast<float>(state.size());
    center_y /= static_cast<float>(state.size());
    for (std::size_t i = 0; i < state.size(); ++i) {
        offset_x_[i] = state.x[i] - center_x;
        offset_y_[i] = state.y[i] - center_y;
        offset_z_[i] = 0.0F;
        state.target_x[i] = x + offset_x_[i];
        state.target_y[i] = y + offset_y_[i];
        state.target_z[i] = z + offset_z_[i];
        cruise_altitudes_[i] = z;
    }
    formation_center_x_ = x;
    formation_center_y_ = y;
    formation_center_z_ = z;
    mark_targets_changed();
    publish_control_updates();
}

void Simulation::step() {
    if (simulation_backend_ != nullptr) {
        publish_control_updates();
        simulation_backend_->step({
            speed_limit_.empty()
                ? std::span<const float>{}
                : std::span<const float>{
                    speed_limit_.data(), speed_limit_.size()},
            obstacles_, control_dt_, config_.physics_dt, 5U});
        transition_phase_ = simulation_backend_->transition_phase();
        time_ += control_dt_;
        return;
    }
    controller_.compute(
        physics_.state(), physics_.velocity_commands(), control_dt_,
        speed_limit_.empty()
            ? std::span<const float>{}
            : std::span<const float>{speed_limit_.data(), speed_limit_.size()});
    constexpr std::size_t substeps = 5;
    for (std::size_t substep = 0; substep < substeps; ++substep) {
        physics_.step(config_.physics_dt);
    }
    time_ += control_dt_;
    detect_crashes();
    advance_transition();
}

}  // namespace drone
