#include "render/window.hpp"

#include "render/gl/context.hpp"

#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace drone::render {
namespace {

void glfw_error(int code, const char* description) {
    std::cerr << "GLFW error " << code << ": "
              << (description != nullptr ? description : "unknown error") << '\n';
}

}  // namespace

Window::Window(const WindowConfig& config) {
    glfwSetErrorCallback(glfw_error);
    if (glfwInit() != GLFW_TRUE) throw std::runtime_error("could not initialize GLFW");

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 5);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifndef NDEBUG
    glfwWindowHint(GLFW_OPENGL_DEBUG_CONTEXT, GLFW_TRUE);
#endif
    handle_ = glfwCreateWindow(config.width, config.height, config.title, nullptr, nullptr);
    if (handle_ == nullptr) {
        glfwTerminate();
        throw std::runtime_error("could not create an OpenGL 4.5 window");
    }
    glfwMakeContextCurrent(handle_);
    try {
        initialize_gl_context();
    } catch (...) {
        glfwDestroyWindow(handle_);
        handle_ = nullptr;
        glfwTerminate();
        throw;
    }
    glfwSwapInterval(config.vsync ? 1 : 0);
}

Window::~Window() {
    if (handle_ != nullptr) glfwDestroyWindow(handle_);
    glfwTerminate();
}

bool Window::should_close() const noexcept { return glfwWindowShouldClose(handle_) != 0; }
void Window::poll() noexcept { glfwPollEvents(); }
void Window::swap() noexcept { glfwSwapBuffers(handle_); }

int Window::width() const noexcept {
    int value = 0;
    int ignored = 0;
    glfwGetFramebufferSize(handle_, &value, &ignored);
    return value;
}

int Window::height() const noexcept {
    int ignored = 0;
    int value = 0;
    glfwGetFramebufferSize(handle_, &ignored, &value);
    return value;
}

float Window::content_scale() const noexcept {
    float x_scale = 1.0F;
    float y_scale = 1.0F;
    glfwGetWindowContentScale(handle_, &x_scale, &y_scale);
    return std::max({x_scale, y_scale, 1.0F});
}

bool Window::save_screenshot(const std::filesystem::path& path) const {
    const int image_width = width();
    const int image_height = height();
    if (image_width <= 0 || image_height <= 0) return false;

    std::vector<unsigned char> pixels(
        static_cast<std::size_t>(image_width) * static_cast<std::size_t>(image_height) * 4U);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_FRONT);
    glReadPixels(0, 0, image_width, image_height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());

    const std::size_t row_bytes = static_cast<std::size_t>(image_width) * 4U;
    for (int y = 0; y < image_height / 2; ++y) {
        auto* top = pixels.data() + static_cast<std::size_t>(y) * row_bytes;
        auto* bottom = pixels.data() +
                       static_cast<std::size_t>(image_height - y - 1) * row_bytes;
        std::swap_ranges(top, top + row_bytes, bottom);
    }

    std::error_code error;
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path(), error);
        if (error) return false;
    }
    const std::string filename = path.string();
    return stbi_write_png(filename.c_str(), image_width, image_height, 4, pixels.data(),
                          static_cast<int>(row_bytes)) != 0;
}

}  // namespace drone::render
