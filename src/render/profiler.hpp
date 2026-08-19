#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

namespace drone::render {

enum class Stage {
    frame, sim, telemetry_readback, telemetry, replay, pack, shadow, opaque,
    ui, present, count_
};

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
    // A ring dedicated to exactly one (stage, channel) pair. `head`/`count`
    // are private to this ring, so a stage sampled on some frames and not
    // others keeps its own live samples contiguous at indices [0, count) —
    // never mixed with another stage's writes or with never-written slots.
    struct Ring {
        std::vector<double> samples;
        mutable std::vector<double> percentile_scratch;
        std::vector<std::uint64_t> frame_numbers;  // real frame number per sample
        std::size_t head = 0;   // index for next write
        std::size_t count = 0;  // live samples, capped at samples.size()
        double sum = 0.0;       // running sum for allocation-free O(1) means

        explicit Ring(std::size_t window)
            : samples(window, 0.0), percentile_scratch(window, 0.0),
              frame_numbers(window, 0) {}
    };

    std::size_t window_;
    std::uint64_t frame_count_ = 0;
    std::uint64_t dropped_count_ = 0;

    // One ring per stage per channel; sized and allocated once in the constructor.
    std::vector<Ring> cpu_rings_;
    std::vector<Ring> gpu_rings_;

    // Ledger of real frame numbers for the last `window_` calls to end_frame(),
    // used only to pick which frames write_csv reports over. Independent of
    // per-stage sampling, since stages may be sampled on a different subset
    // of frames than this ledger's window.
    std::vector<std::uint64_t> frame_ledger_;
    std::size_t ledger_head_ = 0;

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
