#pragma once

#include <string_view>

namespace drone::render {

class ShaderProgram {
public:
    ShaderProgram(std::string_view vertex, std::string_view fragment);
    ~ShaderProgram();
    ShaderProgram(const ShaderProgram&) = delete;
    ShaderProgram& operator=(const ShaderProgram&) = delete;

    void use() const noexcept;
    [[nodiscard]] int uniform(const char* name) const noexcept;

private:
    unsigned int program_ = 0;
};

}  // namespace drone::render
