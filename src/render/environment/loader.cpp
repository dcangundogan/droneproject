#include "render/environment/loader.hpp"

#include <chrono>
#include <utility>

namespace drone::render {

EnvironmentLoader::~EnvironmentLoader() {
    if (pending_.valid()) pending_.wait();
}

bool EnvironmentLoader::request(const std::filesystem::path& directory) {
    if (loading()) return false;
    if (pending_.valid()) static_cast<void>(pending_.get());
    pending_ = std::async(std::launch::async, [directory] {
        return load_environment_pack(directory);
    });
    return true;
}

bool EnvironmentLoader::loading() const noexcept {
    return pending_.valid() &&
        pending_.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
}

std::optional<EnvironmentPack> EnvironmentLoader::poll() {
    if (!pending_.valid() || loading()) return std::nullopt;
    return pending_.get();
}

}  // namespace drone::render
