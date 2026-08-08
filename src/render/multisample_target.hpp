#pragma once

namespace drone::render {

class MultisampleTarget {
public:
    explicit MultisampleTarget(int samples = 0);
    ~MultisampleTarget();
    MultisampleTarget(const MultisampleTarget&) = delete;
    MultisampleTarget& operator=(const MultisampleTarget&) = delete;

    void set_samples(int samples);
    [[nodiscard]] int samples() const noexcept { return samples_; }
    [[nodiscard]] int maximum_samples() const noexcept { return maximum_samples_; }

    void begin(int width, int height);
    void resolve(int width, int height) noexcept;

private:
    void destroy() noexcept;
    void recreate(int width, int height);

    unsigned int framebuffer_ = 0;
    unsigned int color_ = 0;
    unsigned int depth_ = 0;
    int width_ = 0;
    int height_ = 0;
    int samples_ = 0;
    int maximum_samples_ = 1;
    bool dirty_ = true;
};

}  // namespace drone::render
