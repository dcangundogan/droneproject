#include "net/frame_recorder.hpp"

#include <stdexcept>

namespace drone::net {

FrameRecorder::FrameRecorder(std::filesystem::path path, std::size_t queue_size)
    : path_(std::move(path)), queue_(queue_size) {
    if (queue_size == 0) throw std::invalid_argument("recorder queue must not be empty");
    for (auto& slot : queue_) slot.reserve(4096);
}

FrameRecorder::~FrameRecorder() { stop(); }

void FrameRecorder::start() {
    std::lock_guard lock(mutex_);
    if (started_) return;
    output_.open(path_, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!output_) throw std::runtime_error("could not open recording: " + path_.string());
    stopping_ = false;
    started_ = true;
    writer_ = std::thread(&FrameRecorder::write_loop, this);
}

void FrameRecorder::on_line(std::string_view line) noexcept {
    try {
        std::lock_guard lock(mutex_);
        if (count_ == queue_.size() || stopping_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        queue_[tail_].assign(line.data(), line.size());
        tail_ = (tail_ + 1) % queue_.size();
        ++count_;
        ready_.notify_one();
    } catch (...) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
    }
}

void FrameRecorder::stop() {
    {
        std::lock_guard lock(mutex_);
        if (!started_) return;
        stopping_ = true;
    }
    ready_.notify_one();
    if (writer_.joinable()) writer_.join();
    output_.close();
    started_ = false;
}

void FrameRecorder::write_loop() {
    for (;;) {
        std::unique_lock lock(mutex_);
        ready_.wait(lock, [this] { return count_ != 0 || stopping_; });
        if (count_ == 0 && stopping_) break;
        auto& line = queue_[head_];
        lock.unlock();
        output_ << line << '\n';
        lock.lock();
        line.clear();
        head_ = (head_ + 1) % queue_.size();
        --count_;
    }
    output_.flush();
}

}  // namespace drone::net
