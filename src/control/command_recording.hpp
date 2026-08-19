#pragma once

#include "control/command_center.hpp"
#include "net/frame_recorder.hpp"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <span>
#include <vector>

namespace drone {

struct RecordedCommand {
    double timestamp = 0.0;
    CommandRequest request;
    // Group and selection targets are normalized to this immutable selection
    // so later group edits cannot change playback behavior.
    std::vector<std::size_t> selection_snapshot;
};

class CommandSidecarRecorder {
public:
    explicit CommandSidecarRecorder(const std::filesystem::path& path);
    ~CommandSidecarRecorder();
    CommandSidecarRecorder(const CommandSidecarRecorder&) = delete;
    CommandSidecarRecorder& operator=(const CommandSidecarRecorder&) = delete;

    void record(const CommandRequest& request,
                std::span<const std::size_t> current_selection,
                const GroupRegistry& groups,
                std::size_t drone_count, double simulation_time) noexcept;
    void stop();
    [[nodiscard]] std::size_t dropped() const noexcept;

private:
    net::FrameRecorder recorder_;
};

[[nodiscard]] std::vector<RecordedCommand> load_command_sidecar(
    const std::filesystem::path& path);

class CommandSidecarPlayback {
public:
    explicit CommandSidecarPlayback(std::vector<RecordedCommand> commands);

    // Issues all due records through the ordinary R8 queue. A full queue
    // leaves the next command pending for a later tick.
    void tick(CommandCenter& center, std::size_t drone_count,
              double simulation_time);
    [[nodiscard]] bool finished() const noexcept {
        return next_ >= commands_.size();
    }
    [[nodiscard]] std::size_t remaining() const noexcept {
        return commands_.size() - next_;
    }

private:
    std::vector<RecordedCommand> commands_;
    std::size_t next_ = 0;
};

}  // namespace drone
