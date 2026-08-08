#pragma once

#include <filesystem>

struct GLFWwindow;

namespace drone::render {

struct WindowConfig {
    int width;
    int height;
    const char* title;
    bool vsync = true;
};

class Window {
public:
    explicit Window(const WindowConfig& config);
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool should_close() const noexcept;
    void poll() noexcept;
    void swap() noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] float content_scale() const noexcept;
    [[nodiscard]] GLFWwindow* handle() const noexcept { return handle_; }
    [[nodiscard]] bool save_screenshot(const std::filesystem::path& path) const;

private:
    GLFWwindow* handle_ = nullptr;
};

}  // namespace drone::render
