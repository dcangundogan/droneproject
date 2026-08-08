#include "render/gl/shader.hpp"

#include <glad/gl.h>

#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace drone::render {
namespace {

std::string numbered(std::string_view source) {
    std::ostringstream output;
    std::istringstream input{std::string(source)};
    std::string line;
    int number = 1;
    while (std::getline(input, line)) output << number++ << ": " << line << '\n';
    return output.str();
}

std::string info_log(GLuint object, bool program) {
    GLint length = 0;
    if (program) glGetProgramiv(object, GL_INFO_LOG_LENGTH, &length);
    else glGetShaderiv(object, GL_INFO_LOG_LENGTH, &length);
    std::vector<char> buffer(static_cast<std::size_t>(length > 1 ? length : 1));
    if (program) glGetProgramInfoLog(object, length, nullptr, buffer.data());
    else glGetShaderInfoLog(object, length, nullptr, buffer.data());
    return std::string(buffer.data());
}

GLuint compile(GLenum type, std::string_view source, const char* label) {
    const GLuint shader = glCreateShader(type);
    const char* data = source.data();
    const GLint length = static_cast<GLint>(source.size());
    glShaderSource(shader, 1, &data, &length);
    glCompileShader(shader);
    GLint okay = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &okay);
    if (okay == GL_TRUE) return shader;
    const std::string log = info_log(shader, false);
    glDeleteShader(shader);
    throw std::runtime_error(std::string(label) + " shader compile failed:\n" + log +
                             "\nSource:\n" + numbered(source));
}

}  // namespace

ShaderProgram::ShaderProgram(std::string_view vertex, std::string_view fragment) {
    const GLuint vertex_shader = compile(GL_VERTEX_SHADER, vertex, "vertex");
    GLuint fragment_shader = 0;
    try {
        fragment_shader = compile(GL_FRAGMENT_SHADER, fragment, "fragment");
        program_ = glCreateProgram();
        glAttachShader(program_, vertex_shader);
        glAttachShader(program_, fragment_shader);
        glLinkProgram(program_);
        GLint okay = GL_FALSE;
        glGetProgramiv(program_, GL_LINK_STATUS, &okay);
        if (okay != GL_TRUE) {
            throw std::runtime_error("shader link failed:\n" + info_log(program_, true) +
                                     "\nVertex source:\n" + numbered(vertex) +
                                     "\nFragment source:\n" + numbered(fragment));
        }
    } catch (...) {
        if (program_ != 0) glDeleteProgram(program_);
        program_ = 0;
        glDeleteShader(vertex_shader);
        if (fragment_shader != 0) glDeleteShader(fragment_shader);
        throw;
    }
    glDetachShader(program_, vertex_shader);
    glDetachShader(program_, fragment_shader);
    glDeleteShader(vertex_shader);
    glDeleteShader(fragment_shader);
}

ShaderProgram::~ShaderProgram() {
    if (program_ != 0) glDeleteProgram(program_);
}

void ShaderProgram::use() const noexcept { glUseProgram(program_); }

int ShaderProgram::uniform(const char* name) const noexcept {
    return glGetUniformLocation(program_, name);
}

}  // namespace drone::render
