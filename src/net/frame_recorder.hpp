#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace drone::net {

class FrameRecorder {
public:
    explicit FrameRecorder(std::filesystem::path path, std::size_t queue_size = 4096);
    ~FrameRecorder();
    FrameRecorder(const FrameRecorder&) = delete;
    FrameRecorder& operator=(const FrameRecorder&) = delete;

    void start();
    void on_line(std::string_view line) noexcept;
    void stop();
    [[nodiscard]] std::size_t dropped() const noexcept { return dropped_.load(); }

private:
    void write_loop();

    std::filesystem::path path_;
    std::vector<std::string> queue_;
    std::ofstream output_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::thread writer_;
    std::size_t head_ = 0;
    std::size_t tail_ = 0;
    std::size_t count_ = 0;
    std::atomic<std::size_t> dropped_ = 0;
    bool started_ = false;
    bool stopping_ = false;
};

}  // namespace drone::net
