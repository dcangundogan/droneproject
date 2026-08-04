#pragma once

#include <cstdint>
#include <filesystem>

namespace drone::render {

enum class Stage { frame, replay, pack, shadow, opaque, ui, present, count_ };

class Profiler {
public:
    explicit Profiler(std::size_t window = 1024);
    ~Profiler();

    void begin_frame() noexcept;
    void add_cpu_sample(Stage stage, double milliseconds) noexcept;
    void add_gpu_sample(Stage stage, double milliseconds) noexcept;
    void end_frame() noexcept;

    [[nodiscard]] double mean(Stage stage) const noexcept;
    [[nodiscard]] double p99(Stage stage) const noexcept;
    [[nodiscard]] double last(Stage stage) const noexcept;
    [[nodiscard]] std::uint64_t frames() const noexcept;
    // Frames whose total CPU+present time exceeded 16.667 ms.
    [[nodiscard]] std::uint64_t dropped() const noexcept;

    // Throws std::runtime_error if the file cannot be opened.
    void write_csv(const std::filesystem::path& path) const;

    [[nodiscard]] static const char* stage_name(Stage stage) noexcept;

private:
    std::size_t window_;
    std::uint64_t frame_count_ = 0;
    std::uint64_t dropped_count_ = 0;
    std::size_t head_ = 0;  // Index for next write in ring buffers.

    // Ring buffers: one per stage. Each buffer has 'window_' entries.
    // cpu_samples_[stage_idx][head_] is the most recent sample for that stage.
    double* cpu_samples_;
    double* gpu_samples_;

    // Scratch space for percentile computation: reserved at construction.
    mutable double* scratch_;

    // Per-frame frame and present timings for dropped frame detection.
    double frame_ms_ = 0.0;
    double present_ms_ = 0.0;
};

// RAII CPU timer: adds its elapsed span to `stage` on destruction.
class ScopedCpuTimer {
public:
    ScopedCpuTimer(Profiler& profiler, Stage stage) noexcept;
    ~ScopedCpuTimer();

private:
    Profiler& profiler_;
    Stage stage_;
    std::uint64_t start_ns_;
};

}  // namespace drone::render
