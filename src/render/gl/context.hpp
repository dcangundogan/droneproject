#pragma once

namespace drone::render {

// Loads GL symbols for the current GLFW context and enforces the renderer's
// OpenGL 4.5 core baseline.
void initialize_gl_context();

}  // namespace drone::render
