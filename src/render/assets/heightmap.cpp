#include "render/assets/heightmap.hpp"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

namespace drone::render {
namespace {

[[nodiscard]] bool valid(const Heightmap& map) noexcept {
    if (map.width <= 0 || map.height <= 0) {
        return false;
    }
    const auto width = static_cast<std::size_t>(map.width);
    const auto height = static_cast<std::size_t>(map.height);
    return height <= map.red.max_size() / width && map.red.size() == width * height;
}

[[nodiscard]] float texel_height(
    const Heightmap& map, int x, int y, float max_height) noexcept {
    x = std::clamp(x, 0, map.width - 1);
    y = std::clamp(y, 0, map.height - 1);
    const auto index = static_cast<std::size_t>(y) *
                       static_cast<std::size_t>(map.width) +
                       static_cast<std::size_t>(x);
    return static_cast<float>(map.red[index]) * (max_height / 255.0F);
}

[[nodiscard]] unsigned char encode_normal(float value) noexcept {
    const float encoded = std::round((value * 0.5F + 0.5F) * 255.0F);
    return static_cast<unsigned char>(std::clamp(encoded, 0.0F, 255.0F));
}

}  // namespace

Heightmap load_heightmap(const std::filesystem::path& path) {
    int width = 0;
    int height = 0;
    int source_channels = 0;
    const std::string filename = path.string();
    using Pixels = std::unique_ptr<unsigned char, decltype(&stbi_image_free)>;
    Pixels pixels{
        stbi_load(filename.c_str(), &width, &height, &source_channels, 1),
        &stbi_image_free};
    if (!pixels || width <= 0 || height <= 0) {
        const char* reason = stbi_failure_reason();
        throw std::runtime_error(
            "failed to decode heightmap '" + filename + "': " +
            (reason == nullptr ? "unknown stb_image error" : reason));
    }

    const auto count = static_cast<std::size_t>(width) *
                       static_cast<std::size_t>(height);
    Heightmap result;
    result.width = width;
    result.height = height;
    result.red.assign(pixels.get(), pixels.get() + count);
    return result;
}

std::vector<unsigned char> derive_normal_map(
    const Heightmap& map, float max_height, float world_size) {
    if (!valid(map) || !(world_size > 0.0F)) {
        return {};
    }

    // Ported from viewer/src/data/assets/heightmapNormals.ts:15-55.
    const float pixel_step = world_size / static_cast<float>(map.width);
    std::vector<unsigned char> result(map.red.size() * 4);
    for (int y = 0; y < map.height; ++y) {
        for (int x = 0; x < map.width; ++x) {
            const float dzdx =
                (texel_height(map, x + 1, y, max_height) -
                 texel_height(map, x - 1, y, max_height)) /
                (2.0F * pixel_step);
            const float dzdy =
                (texel_height(map, x, y + 1, max_height) -
                 texel_height(map, x, y - 1, max_height)) /
                (2.0F * pixel_step);
            const glm::vec3 normal = glm::normalize(glm::vec3{-dzdx, -dzdy, 1.0F});
            const auto output =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(map.width) +
                 static_cast<std::size_t>(x)) * 4;
            result[output] = encode_normal(normal.x);
            result[output + 1] = encode_normal(normal.y);
            result[output + 2] = encode_normal(normal.z);
            result[output + 3] = 255;
        }
    }
    return result;
}

float sample_height(
    const Heightmap& map, float u, float v, float max_height) noexcept {
    if (!valid(map)) {
        return 0.0F;
    }
    u = std::clamp(u, 0.0F, 1.0F);
    v = std::clamp(v, 0.0F, 1.0F);
    const float x = u * static_cast<float>(map.width - 1);
    const float y = v * static_cast<float>(map.height - 1);
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const int x1 = std::min(x0 + 1, map.width - 1);
    const int y1 = std::min(y0 + 1, map.height - 1);
    const float tx = x - static_cast<float>(x0);
    const float ty = y - static_cast<float>(y0);
    const float h00 = texel_height(map, x0, y0, max_height);
    const float h10 = texel_height(map, x1, y0, max_height);
    const float h01 = texel_height(map, x0, y1, max_height);
    const float h11 = texel_height(map, x1, y1, max_height);
    const float top = h00 + (h10 - h00) * tx;
    const float bottom = h01 + (h11 - h01) * tx;
    return top + (bottom - top) * ty;
}

}  // namespace drone::render
