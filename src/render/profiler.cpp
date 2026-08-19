#include "render/profiler.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace drone::render {

namespace {
constexpr std::size_t stage_count = static_cast<std::size_t>(Stage::count_);
constexpr double budget_ms = 16.667;  // 60 FPS
}

Profiler::Profiler(std::size_t window)
    : window_(window > 0 ? window : 1),
      cpu_rings_(stage_count, Ring(window_)),
      gpu_rings_(stage_count, Ring(window_)),
      frame_ledger_(window_, 0) {
}

void Profiler::begin_frame() noexcept {
    frame_ms_ = 0.0;
    present_ms_ = 0.0;
}

void Profiler::add_cpu_sample(Stage stage, double milliseconds) noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return;

    Ring& ring = cpu_rings_[idx];
    if (ring.count == window_) ring.sum -= ring.samples[ring.head];
    ring.samples[ring.head] = milliseconds;
    ring.sum += milliseconds;
    ring.frame_numbers[ring.head] = frame_count_;
    ring.head = (ring.head + 1) % window_;
    ring.count = std::min(ring.count + 1, window_);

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

    Ring& ring = gpu_rings_[idx];
    if (ring.count == window_) ring.sum -= ring.samples[ring.head];
    ring.samples[ring.head] = milliseconds;
    ring.sum += milliseconds;
    ring.frame_numbers[ring.head] = frame_count_;
    ring.head = (ring.head + 1) % window_;
    ring.count = std::min(ring.count + 1, window_);
}

void Profiler::end_frame() noexcept {
    frame_ledger_[ledger_head_] = frame_count_;
    ledger_head_ = (ledger_head_ + 1) % window_;
    ++frame_count_;

    // Check if this frame exceeded the budget.
    double total = frame_ms_ + present_ms_;
    if (total > budget_ms) {
        ++dropped_count_;
    }
}

namespace {

// Live samples of a ring always occupy physical indices [0, count) — either
// because the ring hasn't wrapped yet (writes so far landed at 0..count-1
// in order), or because it has fully wrapped (count == capacity and every
// slot holds a live sample). Order within [0, count) is only chronological
// in the unwrapped case, which is fine: mean/p99 are order-independent, and
// `last` is computed separately from `head`.
double ring_mean(double sum, std::size_t count) {
    if (count == 0) return 0.0;
    return sum / static_cast<double>(count);
}

double ring_p99(const std::vector<double>& samples, std::size_t count,
                std::vector<double>& scratch) {
    if (count == 0) return 0.0;

    std::copy_n(samples.begin(), count, scratch.begin());

    // Nearest-rank: index = ceil(99 * (count - 1) / 100). For count == 1
    // this naturally evaluates to index 0 without a special case.
    std::size_t index = (99 * (count - 1) + 99) / 100;
    std::nth_element(
        scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(index),
        scratch.begin() + static_cast<std::ptrdiff_t>(count));
    return scratch[index];
}

}  // namespace

double Profiler::mean_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = cpu_rings_[idx];
    return ring_mean(ring.sum, ring.count);
}

double Profiler::p99_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = cpu_rings_[idx];
    return ring_p99(ring.samples, ring.count, ring.percentile_scratch);
}

double Profiler::last_cpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = cpu_rings_[idx];
    if (ring.count == 0) return 0.0;
    std::size_t last_idx = (ring.head + window_ - 1) % window_;
    return ring.samples[last_idx];
}

double Profiler::mean_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = gpu_rings_[idx];
    return ring_mean(ring.sum, ring.count);
}

double Profiler::p99_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = gpu_rings_[idx];
    return ring_p99(ring.samples, ring.count, ring.percentile_scratch);
}

double Profiler::last_gpu(Stage stage) const noexcept {
    std::size_t idx = static_cast<std::size_t>(stage);
    if (idx >= stage_count) return 0.0;
    const Ring& ring = gpu_rings_[idx];
    if (ring.count == 0) return 0.0;
    std::size_t last_idx = (ring.head + window_ - 1) % window_;
    return ring.samples[last_idx];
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

    // The set of real frame numbers this CSV snapshot reports over: the last
    // `window_` calls to end_frame(), in chronological order.
    std::size_t live_count = std::min(frame_count_, static_cast<std::uint64_t>(window_));
    std::size_t oldest_idx = (frame_count_ <= window_) ? 0 : ledger_head_;

    std::vector<std::uint64_t> report_frames;
    report_frames.reserve(live_count);
    for (std::size_t i = 0; i < live_count; ++i) {
        std::size_t ring_idx = (oldest_idx + i) % window_;
        report_frames.push_back(frame_ledger_[ring_idx]);
    }

    // For each stage, build a frame-number -> value lookup from that stage's
    // own live samples, independently for CPU and GPU (a stage may have been
    // sampled on a different subset of frames for each channel). This is the
    // per-stage/per-sample real frame number required to label CSV rows
    // correctly even when stages are sampled sparsely or unevenly.
    std::vector<std::unordered_map<std::uint64_t, double>> cpu_by_frame(stage_count);
    std::vector<std::unordered_map<std::uint64_t, double>> gpu_by_frame(stage_count);
    for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
        const Ring& cpu_ring = cpu_rings_[stage_idx];
        cpu_by_frame[stage_idx].reserve(cpu_ring.count);
        for (std::size_t i = 0; i < cpu_ring.count; ++i) {
            cpu_by_frame[stage_idx][cpu_ring.frame_numbers[i]] = cpu_ring.samples[i];
        }

        const Ring& gpu_ring = gpu_rings_[stage_idx];
        gpu_by_frame[stage_idx].reserve(gpu_ring.count);
        for (std::size_t i = 0; i < gpu_ring.count; ++i) {
            gpu_by_frame[stage_idx][gpu_ring.frame_numbers[i]] = gpu_ring.samples[i];
        }
    }

    // Rows are grouped by frame (all stages for frame N, then all stages for
    // frame N+1, ...) so consumers can read a frame's full stage breakdown
    // as a contiguous block.
    for (std::uint64_t real_frame : report_frames) {
        for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
            Stage stage = static_cast<Stage>(stage_idx);
            auto cpu_it = cpu_by_frame[stage_idx].find(real_frame);
            auto gpu_it = gpu_by_frame[stage_idx].find(real_frame);
            double cpu = (cpu_it != cpu_by_frame[stage_idx].end()) ? cpu_it->second : 0.0;
            double gpu = (gpu_it != gpu_by_frame[stage_idx].end()) ? gpu_it->second : 0.0;
            out << real_frame << "," << stage_name(stage) << "," << cpu << "," << gpu << "\n";
        }
    }

    // Summary block: CPU and GPU are reported separately so concurrent
    // CPU/GPU work is never summed into an overstated aggregate.
    out << "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped\n";
    for (std::size_t stage_idx = 0; stage_idx < stage_count; ++stage_idx) {
        Stage stage = static_cast<Stage>(stage_idx);
        out << stage_name(stage) << ","
            << mean_cpu(stage) << ","
            << p99_cpu(stage) << ","
            << mean_gpu(stage) << ","
            << p99_gpu(stage) << ","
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
        case Stage::sim:     return "sim";
        case Stage::telemetry_readback: return "telemetry_readback";
        case Stage::telemetry: return "telemetry";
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
