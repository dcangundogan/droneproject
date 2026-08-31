#include "control/metrics_recorder.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace drone {
namespace {

template <typename T>
void write_number(std::ostream& output, T value) {
    std::array<char, 64> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    if (result.ec != std::errc{}) {
        output.setstate(std::ios::failbit);
        return;
    }
    output.write(buffer.data(), result.ptr - buffer.data());
}

void write_text(std::ostream& output, std::string_view value) {
    const bool quoted = value.find_first_of(",\"\r\n") != std::string_view::npos;
    if (!quoted) {
        output.write(value.data(), static_cast<std::streamsize>(value.size()));
        return;
    }
    output.put('"');
    for (const char character : value) {
        if (character == '"') output.put('"');
        output.put(character);
    }
    output.put('"');
}

}  // namespace

MetricsRecorder::MetricsRecorder(
    std::filesystem::path path, MetricsRunIdentity identity,
    std::size_t drone_count, std::size_t queue_capacity)
    : path_(std::move(path)), identity_(std::move(identity)),
      drone_count_(drone_count),
      contact_grid_(drone_count, conservative_contact_distance),
      queue_(queue_capacity) {
    if (drone_count == 0) {
        throw std::invalid_argument("metrics recorder requires at least one drone");
    }
    if (queue_capacity == 0) {
        throw std::invalid_argument("metrics recorder queue must not be empty");
    }
    previous_x_.resize(drone_count);
    previous_y_.resize(drone_count);
    previous_z_.resize(drone_count);
    previous_crashed_.assign(drone_count, 0U);
    if (drone_count > 1U &&
        drone_count > std::numeric_limits<std::size_t>::max() / (drone_count - 1U)) {
        throw std::length_error("drone count is too large for contact tracking");
    }
    const std::size_t pair_count = drone_count * (drone_count - 1U) / 2U;
    const std::size_t contact_bytes = (pair_count + 7U) / 8U;
    previous_contacts_.assign(contact_bytes, 0U);
    current_contacts_.assign(contact_bytes, 0U);
}

MetricsRecorder::~MetricsRecorder() { stop(); }

bool MetricsRecorder::start() noexcept {
    try {
        std::lock_guard lock(mutex_);
        if (started_) return error_code_.load() == 0;
        output_.open(path_, std::ios::out | std::ios::trunc | std::ios::binary);
        if (!output_) {
            set_error("could not open metrics CSV");
            return false;
        }
        write_header();
        output_.put('\n');
        if (!output_) {
            set_error("could not write metrics CSV header");
            output_.close();
            return false;
        }
        stopping_ = false;
        started_ = true;
        writer_ = std::thread(&MetricsRecorder::write_loop, this);
        return true;
    } catch (...) {
        set_error("could not start metrics writer");
        return false;
    }
}

bool MetricsRecorder::sample(
    const TelemetrySnapshot& telemetry, const SwarmState& state,
    const ScenarioLifecycle& lifecycle, double sample_time,
    double state_time) noexcept {
    if (state.size() != drone_count_ || error_code_.load() != 0) return false;
    MetricsRow row;
    derive(row, telemetry, state, lifecycle, sample_time, state_time);
    last_row_ = row;
    std::lock_guard lock(mutex_);
    if (count_ == queue_.size() || stopping_) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    queue_[tail_] = row;
    tail_ = (tail_ + 1U) % queue_.size();
    ++count_;
    ready_.notify_one();
    return true;
}

void MetricsRecorder::stop() noexcept {
    {
        std::lock_guard lock(mutex_);
        if (!started_) return;
        stopping_ = true;
    }
    ready_.notify_one();
    if (writer_.joinable()) writer_.join();
    output_.close();
    if (output_.fail()) set_error("could not close metrics CSV");
    started_ = false;
}

std::string_view MetricsRecorder::error() const noexcept {
    if (error_code_.load() == 0) return {};
    return error_message_.data();
}

std::size_t MetricsRecorder::pair_index(
    std::size_t first, std::size_t second) const noexcept {
    if (first > second) std::swap(first, second);
    return first * drone_count_ - first * (first + 1U) / 2U +
        (second - first - 1U);
}

bool MetricsRecorder::bit_is_set(
    const std::vector<unsigned char>& bits, std::size_t index) const noexcept {
    return (bits[index / 8U] & static_cast<unsigned char>(1U << (index % 8U))) != 0U;
}

void MetricsRecorder::set_bit(
    std::vector<unsigned char>& bits, std::size_t index) noexcept {
    bits[index / 8U] |= static_cast<unsigned char>(1U << (index % 8U));
}

void MetricsRecorder::derive(
    MetricsRow& row, const TelemetrySnapshot& telemetry,
    const SwarmState& state, const ScenarioLifecycle& lifecycle,
    double sample_time, double state_time) noexcept {
    const bool initial_sample = !positions_initialized_;
    if (positions_initialized_) {
        for (std::size_t index = 0; index < drone_count_; ++index) {
            const double dx = static_cast<double>(state.x[index] - previous_x_[index]);
            const double dy = static_cast<double>(state.y[index] - previous_y_[index]);
            const double dz = static_cast<double>(state.z[index] - previous_z_[index]);
            total_path_length_ += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
    }
    for (std::size_t index = 0; index < drone_count_; ++index) {
        previous_x_[index] = state.x[index];
        previous_y_[index] = state.y[index];
        previous_z_[index] = state.z[index];
        if (state.crashed[index] != 0U && previous_crashed_[index] == 0U) {
            ++cumulative_crashes_;
        }
        previous_crashed_[index] = state.crashed[index];
    }
    positions_initialized_ = true;

    std::fill(
        current_contacts_.begin(), current_contacts_.end(),
        static_cast<unsigned char>(0));
    contact_grid_.build_serial(state);
    constexpr float threshold_squared =
        conservative_contact_distance * conservative_contact_distance;
    contact_grid_.for_each_unique_pair(
        state, [&](std::size_t first, std::size_t second) noexcept {
            const float dx = state.x[first] - state.x[second];
            const float dy = state.y[first] - state.y[second];
            const float dz = state.z[first] - state.z[second];
            if (dx * dx + dy * dy + dz * dz > threshold_squared) return;
            const std::size_t pair = pair_index(first, second);
            set_bit(current_contacts_, pair);
            if (!initial_sample && !bit_is_set(previous_contacts_, pair)) {
                ++cumulative_contacts_;
            }
        });
    previous_contacts_.swap(current_contacts_);

    if (!lifecycle.looping && lifecycle.finished && !completion_available_) {
        completion_available_ = true;
        completion_time_ = lifecycle.completion_time_available
            ? lifecycle.completion_time : state_time;
    }

    const bool deadlock_conditions = !lifecycle.looping && !lifecycle.finished &&
        telemetry.active_count != 0U &&
        !lifecycle.gate_satisfied &&
        telemetry.average_speed < deadlock_speed_threshold;
    if (!deadlock_conditions) {
        deadlock_tracking_ = false;
    } else if (!deadlock_tracking_) {
        deadlock_tracking_ = true;
        deadlock_started_at_ = state_time;
        deadlock_center_x_ = telemetry.center_x;
        deadlock_center_y_ = telemetry.center_y;
        deadlock_center_z_ = telemetry.center_z;
    } else {
        const float dx = telemetry.center_x - deadlock_center_x_;
        const float dy = telemetry.center_y - deadlock_center_y_;
        const float dz = telemetry.center_z - deadlock_center_z_;
        if (dx * dx + dy * dy + dz * dz >=
            deadlock_center_threshold * deadlock_center_threshold) {
            deadlock_started_at_ = state_time;
            deadlock_center_x_ = telemetry.center_x;
            deadlock_center_y_ = telemetry.center_y;
            deadlock_center_z_ = telemetry.center_z;
        } else if (state_time - deadlock_started_at_ >= deadlock_duration_seconds) {
            deadlock_latched_ = true;
        }
    }

    row.sample_time = sample_time;
    row.state_time = state_time;
    row.active_count = telemetry.active_count;
    row.total_count = telemetry.total_count;
    row.center_x = telemetry.center_x;
    row.center_y = telemetry.center_y;
    row.center_z = telemetry.center_z;
    row.swarm_radius = telemetry.swarm_radius;
    row.average_altitude = telemetry.average_altitude;
    row.average_speed = telemetry.average_speed;
    row.minimum_separation = telemetry.minimum_separation;
    row.minimum_separation_available = std::isfinite(telemetry.minimum_separation);
    row.minimum_separation_exact = telemetry.minimum_separation_exact;
    row.average_formation_error = telemetry.average_formation_error;
    row.scenario_steps_gated = lifecycle.gated_steps;
    row.separation_warning_pairs = telemetry.separation_warning_pairs;
    row.cumulative_crashes = cumulative_crashes_;
    row.cumulative_contacts = cumulative_contacts_;
    row.total_path_length = total_path_length_;
    row.mean_path_length = total_path_length_ / static_cast<double>(drone_count_);
    row.scenario_step = lifecycle.step_index;
    row.scenario_step_count = lifecycle.step_count;
    row.scenario_finished = lifecycle.finished;
    row.scenario_looping = lifecycle.looping;
    row.completion_available = completion_available_;
    row.completion_time = completion_time_;
    row.deadlock = deadlock_latched_;
}

void MetricsRecorder::write_header() {
    output_ << "schema_version,run_id,seed,backend,neighbor_search,drone_count,scenario,"
               "sample_time,state_time,active_count,total_count,center_x,center_y,center_z,"
               "swarm_radius,average_altitude,average_speed,minimum_separation,"
               "minimum_separation_status,average_formation_error,separation_warning_pairs,"
               "cumulative_crashes,cumulative_conservative_contacts,total_path_length,"
               "mean_path_length,scenario_step,scenario_step_count,scenario_steps_gated,"
               "completion_status,"
               "completion_time,deadlock";
}

void MetricsRecorder::write_row(const MetricsRow& row) {
    write_text(output_, schema_version); output_.put(',');
    write_text(output_, identity_.run_id); output_.put(',');
    write_number(output_, identity_.seed); output_.put(',');
    write_text(output_, identity_.backend); output_.put(',');
    write_text(output_, identity_.neighbor_search); output_.put(',');
    write_number(output_, identity_.drone_count); output_.put(',');
    write_text(output_, identity_.scenario); output_.put(',');
    write_number(output_, row.sample_time); output_.put(',');
    write_number(output_, row.state_time); output_.put(',');
    write_number(output_, row.active_count); output_.put(',');
    write_number(output_, row.total_count); output_.put(',');
    write_number(output_, row.center_x); output_.put(',');
    write_number(output_, row.center_y); output_.put(',');
    write_number(output_, row.center_z); output_.put(',');
    write_number(output_, row.swarm_radius); output_.put(',');
    write_number(output_, row.average_altitude); output_.put(',');
    write_number(output_, row.average_speed); output_.put(',');
    if (row.minimum_separation_available) write_number(output_, row.minimum_separation);
    else write_text(output_, "unavailable");
    output_.put(',');
    write_text(output_, !row.minimum_separation_available ? "unavailable" :
        (row.minimum_separation_exact ? "exact" : "limited"));
    output_.put(',');
    write_number(output_, row.average_formation_error); output_.put(',');
    write_number(output_, row.separation_warning_pairs); output_.put(',');
    write_number(output_, row.cumulative_crashes); output_.put(',');
    write_number(output_, row.cumulative_contacts); output_.put(',');
    write_number(output_, row.total_path_length); output_.put(',');
    write_number(output_, row.mean_path_length); output_.put(',');
    write_number(output_, row.scenario_step); output_.put(',');
    write_number(output_, row.scenario_step_count); output_.put(',');
    write_number(output_, row.scenario_steps_gated); output_.put(',');
    write_text(output_, row.scenario_looping ? "looping" :
        (row.scenario_finished ? "completed" : "unfinished"));
    output_.put(',');
    if (row.completion_available) write_number(output_, row.completion_time);
    else write_text(output_, "unavailable");
    output_.put(',');
    write_number(output_, row.deadlock ? 1 : 0);
}

void MetricsRecorder::write_loop() noexcept {
    for (;;) {
        MetricsRow row;
        {
            std::unique_lock lock(mutex_);
            ready_.wait(lock, [this] { return count_ != 0U || stopping_; });
            if (count_ == 0U && stopping_) break;
            row = queue_[head_];
            head_ = (head_ + 1U) % queue_.size();
            --count_;
        }
        write_row(row);
        output_.put('\n');
        if (!output_) {
            set_error("could not write metrics CSV row");
            break;
        }
        rows_written_.fetch_add(1U, std::memory_order_relaxed);
    }
    output_.flush();
    if (!output_) set_error("could not flush metrics CSV");
}

void MetricsRecorder::set_error(std::string_view message) noexcept {
    int expected = 0;
    if (!error_code_.compare_exchange_strong(expected, 1)) return;
    const std::size_t length = std::min(message.size(), error_message_.size() - 1U);
    std::memcpy(error_message_.data(), message.data(), length);
    error_message_[length] = '\0';
}

}  // namespace drone
