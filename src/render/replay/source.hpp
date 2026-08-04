#pragma once

#include "net/protocol.hpp"
#include "sim/obstacles.hpp"

#include <cstddef>
#include <filesystem>
#include <vector>

namespace drone::render {

// One decoded frame, borrowed from the source's storage.
struct FrameView {
    double t = 0.0;
    std::size_t count = 0;
    const float* x;
    const float* y;
    const float* z;
    const float* yaw;
    const unsigned char* armed;
    const unsigned char* crashed;
};

struct ReplayStats {
    std::size_t frames = 0;
    std::size_t skipped_lines = 0;
    double duration = 0.0;
    bool from_cache = false;
};

// Streams a protocol-v1 JSONL recording into Structure-of-Arrays float
// storage and exposes a virtual playback clock over it. Only the fields the
// renderer draws (x, y, z, yaw, armed, crashed) are retained; velocity,
// battery, health and targets are decoded by ProtocolDecoder and dropped
// immediately, which is what keeps a 10 s / 10,000-drone fixture around
// 174 MB resident instead of ~520 MB. Caches its parse in a `<path>.dvr`
// binary sidecar so repeat loads skip re-parsing the JSONL entirely.
class ReplaySource {
public:
    // Throws std::runtime_error when the file cannot be read at all.
    explicit ReplaySource(const std::filesystem::path& jsonl);

    [[nodiscard]] const net::Meta& meta() const noexcept;
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept;
    [[nodiscard]] const ReplayStats& stats() const noexcept;

    void advance(double wall_delta_seconds) noexcept;  // honours speed/paused/loop
    void seek(double sim_time) noexcept;
    void set_speed(double speed) noexcept;  // clamped to [0.25, 4.0]
    void set_paused(bool paused) noexcept;
    void set_loop(bool loop) noexcept;

    [[nodiscard]] bool paused() const noexcept;
    [[nodiscard]] double speed() const noexcept;
    [[nodiscard]] double position() const noexcept;    // current sim time
    [[nodiscard]] FrameView current() const noexcept;  // nearest frame at or before position

private:
    // Returns true and fully populates state from `sidecar` when its header
    // matches `jsonl`'s current size/mtime; otherwise leaves state untouched.
    bool load_from_cache(
        const std::filesystem::path& sidecar, const std::filesystem::path& jsonl
    );
    // Streams `jsonl` line by line into the SoA buffers. Throws
    // std::runtime_error if the file cannot be opened.
    void parse_jsonl(const std::filesystem::path& jsonl);
    // Best-effort write of `sidecar`; failures are logged and swallowed.
    void write_cache(
        const std::filesystem::path& sidecar, const std::filesystem::path& jsonl
    ) const;

    net::Meta meta_;
    std::vector<Obstacle> obstacles_;
    ReplayStats stats_;

    std::size_t drone_count_ = 0;
    std::vector<double> frame_times_;
    std::vector<float> pos_x_;
    std::vector<float> pos_y_;
    std::vector<float> pos_z_;
    std::vector<float> yaw_;
    std::vector<unsigned char> armed_;
    std::vector<unsigned char> crashed_;

    bool paused_ = false;
    bool loop_ = false;
    double speed_ = 1.0;
    double position_ = 0.0;
};

}  // namespace drone::render
