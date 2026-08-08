#include "render/gl/context.hpp"

#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <iostream>
#include <stdexcept>
#include <string>

namespace drone::render {
namespace {

void GLAD_API_PTR debug_message(GLenum, GLenum, GLuint, GLenum severity,
                                GLsizei, const GLchar* message, const void*) {
    if (severity == GL_DEBUG_SEVERITY_HIGH || severity == GL_DEBUG_SEVERITY_MEDIUM) {
        std::cerr << "OpenGL: " << (message != nullptr ? message : "unknown debug message")
                  << '\n';
    }
}

}  // namespace

void initialize_gl_context() {
    const int version = gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress));
    if (version == 0) {
        throw std::runtime_error("could not load OpenGL functions");
    }
    const auto* version_text = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    const int major = GLAD_VERSION_MAJOR(version);
    const int minor = GLAD_VERSION_MINOR(version);
    if (major < 4 || (major == 4 && minor < 5)) {
        throw std::runtime_error(
            "OpenGL 4.5 is required; context reports " +
            std::string(version_text != nullptr ? version_text : "an unknown version"));
    }

    if (GLAD_GL_VERSION_4_3 != 0) {
        glEnable(GL_DEBUG_OUTPUT);
        glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);
        glDebugMessageCallback(debug_message, nullptr);
    }
}

}  // namespace drone::render
