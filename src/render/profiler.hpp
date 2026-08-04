#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

namespace drone::render {

enum class Stage { frame, replay, pack, shadow, opaque, ui, present, count_ };

class Profiler {
public:
    explicit Profiler(std::size_t window = 1024);

    void begin_frame() noexcept;
    void add_cpu_sample(Stage stage, double milliseconds) noexcept;
    void add_gpu_sample(Stage stage, double milliseconds) noexcept;
    void end_frame() noexcept;

    [[nodiscard]] double mean_cpu(Stage stage) const noexcept;
    [[nodiscard]] double p99_cpu(Stage stage) const noexcept;
    [[nodiscard]] double last_cpu(Stage stage) const noexcept;
    [[nodiscard]] double mean_gpu(Stage stage) const noexcept;
    [[nodiscard]] double p99_gpu(Stage stage) const noexcept;
    [[nodiscard]] double last_gpu(Stage stage) const noexcept;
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
    std::vector<double> cpu_samples_;
    std::vector<double> gpu_samples_;
    std::vector<std::uint64_t> frame_numbers_;

    // Per-stage sample counts (track how many real samples for each stage/channel).
    // cpu_sample_counts[stage_idx] = number of actual CPU samples for that stage
    // gpu_sample_counts[stage_idx] = number of actual GPU samples for that stage
    std::vector<std::size_t> cpu_sample_counts_;
    std::vector<std::size_t> gpu_sample_counts_;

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
