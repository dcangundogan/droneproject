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
    : window_(window),
      cpu_samples_(new double[stage_count * window]),
      gpu_samples_(new double[stage_count * window]),
      scratch_(new double[window]) {
    // Initialize all samples to 0.0.
    std::fill(cpu_samples_, cpu_samples_ + stage_count * window, 0.0);
    std::fill(gpu_samples_, gpu_samples_ + stage_count * window, 0.0);
}

Profiler::~Profiler() {
    delete[] cpu_samples_;
    delete[] gpu_samples_;
    delete[] scratch_;
}

void Profiler::begin_frame() noexcept {
    frame_ms_ = 0.0;
    present_ms_ = 0.0;
}

void Profiler::add_cpu_sample(Stage stage, double milliseconds) noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return;
    cpu_samples_[idx * window_ + head_] = milliseconds;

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
}

void Profiler::end_frame() noexcept {
    ++frame_count_;

    // Check if this frame exceeded the budget.
    double total = frame_ms_ + present_ms_;
    if (total > budget_ms) {
        ++dropped_count_;
    }

    // Advance ring buffer head.
    head_ = (head_ + 1) % window_;
}

double Profiler::mean(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    if (frame_count_ == 0) return 0.0;

    // Determine how many samples are actually valid.
    std::size_t count = std::min(frame_count_, window_);

    double sum = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        sum += cpu_samples_[idx * window_ + i] + gpu_samples_[idx * window_ + i];
    }

    return sum / static_cast<double>(count);
}

double Profiler::p99(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    if (frame_count_ == 0) return 0.0;

    // Determine how many samples are actually valid.
    std::size_t count = std::min(frame_count_, window_);

    // Copy samples to scratch space.
    for (std::size_t i = 0; i < count; ++i) {
        scratch_[i] = cpu_samples_[idx * window_ + i] + gpu_samples_[idx * window_ + i];
    }

    // Sort for percentile calculation.
    std::sort(scratch_, scratch_ + count);

    // Nearest-rank method: index = ceil(p * (n - 1) / 100)
    // This ensures that with n samples, the 99th percentile is at index ceil(0.99 * (n - 1))
    // For 100 samples: index = ceil(0.99 * 99) = ceil(98.01) = 99 (the last element) ✓
    // For 4 samples: index = ceil(0.99 * 3) = ceil(2.97) = 3 (the last element) ✓

    if (count == 1) {
        return scratch_[0];
    }

    // index = ceil(99 * (count - 1) / 100)
    // Using integer arithmetic: ceil(a/b) = (a + b - 1) / b
    std::size_t index = (99 * (count - 1) + 99) / 100;

    return scratch_[index];
}

double Profiler::last(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;

    if (frame_count_ == 0) return 0.0;

    // The last sample is at (head_ - 1 + window_) % window_.
    std::size_t last_idx = (head_ + window_ - 1) % window_;
    return cpu_samples_[idx * window_ + last_idx] + gpu_samples_[idx * window_ + last_idx];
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

    // Write per-frame rows.
    std::size_t count = std::min(frame_count_, window_);
    for (std::size_t frame_idx = 0; frame_idx < count; ++frame_idx) {
        for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
            Stage stage = static_cast<Stage>(stage_idx);
            double cpu = cpu_samples_[stage_idx * window_ + frame_idx];
            double gpu = gpu_samples_[stage_idx * window_ + frame_idx];
            out << frame_idx << "," << stage_name(stage) << "," << cpu << "," << gpu << "\n";
        }
    }

    // Write summary block.
    out << "# stage,mean_ms,p99_ms,frames,dropped\n";
    for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
        Stage stage = static_cast<Stage>(stage_idx);
        out << stage_name(stage) << ","
            << mean(stage) << ","
            << p99(stage) << ","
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
    : profiler_(profiler), stage_(stage) {
    start_ns_ = std::chrono::steady_clock::now().time_since_epoch().count();
}

ScopedCpuTimer::~ScopedCpuTimer() {
    std::uint64_t end_ns = std::chrono::steady_clock::now().time_since_epoch().count();
    double elapsed_ms = static_cast<double>(end_ns - start_ns_) / 1e6;
    profiler_.add_cpu_sample(stage_, elapsed_ms);
}

}  // namespace drone::render
