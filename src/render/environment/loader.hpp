#pragma once

#include "render/environment/pack.hpp"

#include <filesystem>
#include <future>
#include <optional>

namespace drone::render {

// The worker owns all filesystem access and JSON validation. OpenGL objects
// remain render-thread-owned and are installed only after poll() returns a
// complete pack, leaving the current scene untouched on failure.
class EnvironmentLoader {
public:
    EnvironmentLoader() = default;
    ~EnvironmentLoader();
    EnvironmentLoader(const EnvironmentLoader&) = delete;
    EnvironmentLoader& operator=(const EnvironmentLoader&) = delete;

    [[nodiscard]] bool request(const std::filesystem::path& directory);
    [[nodiscard]] bool loading() const noexcept;
    [[nodiscard]] std::optional<EnvironmentPack> poll();

private:
    std::future<EnvironmentPack> pending_;
};

}  // namespace drone::render
