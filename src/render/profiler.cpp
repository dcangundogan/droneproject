#include "render/profiler.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace drone::render {

namespace {
constexpr std::size_t stage_count = static_cast<std::size_t>(Stage::count_);
constexpr double budget_ms = 16.667;  // 60 FPS
}

Profiler::Profiler(std::size_t window)
    : window_(window > 0 ? window : 1),
      cpu_samples_(stage_count * window_, 0.0),
      gpu_samples_(stage_count * window_, 0.0),
      frame_numbers_(window_, 0),
      cpu_sample_counts_(stage_count, 0),
      gpu_sample_counts_(stage_count, 0) {
}

void Profiler::begin_frame() noexcept {
    frame_ms_ = 0.0;
    present_ms_ = 0.0;
}

void Profiler::add_cpu_sample(Stage stage, double milliseconds) noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return;
    cpu_samples_[idx * window_ + head_] = milliseconds;
    cpu_sample_counts_[idx] = std::min(cpu_sample_counts_[idx] + 1, window_);

    // Track frame and present times separately for dropped frame detection.
    if (stage == Stage::frame) {
        frame_ms_ = milliseconds;
    } else if (stage == Stage::present) {
        present_ms_ = milliseconds;
    }
}

void Profiler::add_gpu_sample(Stage stage, double milliseconds) noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return;
    gpu_samples_[idx * window_ + head_] = milliseconds;
    gpu_sample_counts_[idx] = std::min(gpu_sample_counts_[idx] + 1, window_);
}

void Profiler::end_frame() noexcept {
    frame_numbers_[head_] = frame_count_;
    ++frame_count_;

    // Check if this frame exceeded the budget.
    double total = frame_ms_ + present_ms_;
    if (total > budget_ms) {
        ++dropped_count_;
    }

    // Advance ring buffer head.
    head_ = (head_ + 1) % window_;
}

double Profiler::mean_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    std::size_t count = cpu_sample_counts_[idx];
    if (count == 0) return 0.0;

    double sum = 0.0;
    for (std::size_t i = 0; i < window_; ++i) {
        sum += cpu_samples_[idx * window_ + i];
    }

    return sum / static_cast<double>(count);
}

double Profiler::p99_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    std::size_t count = cpu_sample_counts_[idx];
    if (count == 0) return 0.0;

    // Allocate scratch space on the stack for this calculation.
    std::vector<double> scratch(count);

    // Copy samples to scratch space.
    for (std::size_t i = 0; i < count; ++i) {
        scratch[i] = cpu_samples_[idx * window_ + i];
    }

    // Sort for percentile calculation.
    std::sort(scratch.begin(), scratch.end());

    // Nearest-rank method: index = ceil(99 * (count - 1) / 100)
    if (count == 1) {
        return scratch[0];
    }

    // index = ceil(99 * (count - 1) / 100)
    // Using integer arithmetic: ceil(a/b) = (a + b - 1) / b
    std::size_t index = (99 * (count - 1) + 99) / 100;

    return scratch[index];
}

double Profiler::last_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    if (cpu_sample_counts_[idx] == 0) return 0.0;

    // The last sample is at (head_ - 1 + window_) % window_.
    std::size_t last_idx = (head_ + window_ - 1) % window_;
    return cpu_samples_[idx * window_ + last_idx];
}

double Profiler::mean_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    std::size_t count = gpu_sample_counts_[idx];
    if (count == 0) return 0.0;

    double sum = 0.0;
    for (std::size_t i = 0; i < window_; ++i) {
        sum += gpu_samples_[idx * window_ + i];
    }

    return sum / static_cast<double>(count);
}

double Profiler::p99_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    std::size_t count = gpu_sample_counts_[idx];
    if (count == 0) return 0.0;

    // Allocate scratch space on the stack for this calculation.
    std::vector<double> scratch(count);

    // Copy samples to scratch space.
    for (std::size_t i = 0; i < count; ++i) {
        scratch[i] = gpu_samples_[idx * window_ + i];
    }

    // Sort for percentile calculation.
    std::sort(scratch.begin(), scratch.end());

    // Nearest-rank method: index = ceil(99 * (count - 1) / 100)
    if (count == 1) {
        return scratch[0];
    }

    // index = ceil(99 * (count - 1) / 100)
    // Using integer arithmetic: ceil(a/b) = (a + b - 1) / b
    std::size_t index = (99 * (count - 1) + 99) / 100;

    return scratch[index];
}

double Profiler::last_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    if (gpu_sample_counts_[idx] == 0) return 0.0;

    // The last sample is at (head_ - 1 + window_) % window_.
    std::size_t last_idx = (head_ + window_ - 1) % window_;
    return gpu_samples_[idx * window_ + last_idx];
}

std::uint64_t Profiler::frames() const noexcept {
    return frame_count_;
}

std::uint64_t Profiler::dropped() const noexcept {
    return dropped_count_;
}

void Profiler::write_csv(const std::filesystem::path& path) const {
    std::ofstream out(path);
    if (!out.is_open()) {
        throw std::runtime_error("Cannot open file for writing: " + path.string());
    }

    // Write header.
    out << "frame,stage,cpu_ms,gpu_ms\n";

    // Determine how many live samples we have.
    std::size_t live_count = std::min(frame_count_, window_);

    // Write per-frame rows in chronological order (oldest first).
    // Find the oldest sample in the ring.
    std::size_t oldest_idx;
    if (frame_count_ <= window_) {
        // Ring hasn't wrapped yet, oldest is at index 0.
        oldest_idx = 0;
    } else {
        // Ring has wrapped, oldest is at current head_.
        oldest_idx = head_;
    }

    // Iterate through live samples in chronological order.
    for (std::size_t i = 0; i < live_count; ++i) {
        std::size_t ring_idx = (oldest_idx + i) % window_;
        std::uint64_t real_frame = frame_numbers_[ring_idx];

        for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
            Stage stage = static_cast<Stage>(stage_idx);
            double cpu = cpu_samples_[stage_idx * window_ + ring_idx];
            double gpu = gpu_samples_[stage_idx * window_ + ring_idx];
            out << real_frame << "," << stage_name(stage) << "," << cpu << "," << gpu << "\n";
        }
    }

    // Write summary block.
    out << "# stage,mean_ms,p99_ms,frames,dropped\n";
    for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
        Stage stage = static_cast<Stage>(stage_idx);
        // Sum CPU and GPU for backward compatibility with brief's CSV schema
        double cpu_mean = mean_cpu(stage);
        double gpu_mean = mean_gpu(stage);
        double cpu_p99 = p99_cpu(stage);
        double gpu_p99 = p99_gpu(stage);
        out << stage_name(stage) << ","
            << (cpu_mean + gpu_mean) << ","
            << (cpu_p99 + gpu_p99) << ","
            << frames() << ","
            << dropped() << "\n";
    }

    if (!out.good()) {
        throw std::runtime_error("Write error to file: " + path.string());
    }
}

const char* Profiler::stage_name(Stage stage) noexcept {
    switch (stage) {
        case Stage::frame:   return "frame";
        case Stage::replay:  return "replay";
        case Stage::pack:    return "pack";
        case Stage::shadow:  return "shadow";
        case Stage::opaque:  return "opaque";
        case Stage::ui:      return "ui";
        case Stage::present: return "present";
        case Stage::count_:  return "count_";
    }
    return "unknown";
}

ScopedCpuTimer::ScopedCpuTimer(Profiler& profiler, Stage stage) noexcept
    : profiler_(profiler), stage_(stage),
      start_ns_(std::chrono::steady_clock::now().time_since_epoch().count()) {
}

ScopedCpuTimer::~ScopedCpuTimer() {
    auto end_time = std::chrono::steady_clock::now();
    auto start_time = std::chrono::steady_clock::time_point(
        std::chrono::steady_clock::duration(start_ns_));
    std::chrono::duration<double, std::milli> elapsed = end_time - start_time;
    profiler_.add_cpu_sample(stage_, elapsed.count());
}

}  // namespace drone::render
