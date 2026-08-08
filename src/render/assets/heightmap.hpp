#pragma once

#include <filesystem>
#include <vector>

namespace drone::render {

struct Heightmap {
    int width = 0;
    int height = 0;
    std::vector<unsigned char> red;
};

// Throws std::runtime_error when the image cannot be decoded.
[[nodiscard]] Heightmap load_heightmap(const std::filesystem::path& path);

// Central-difference normal map, RGBA8, encoded as n * 0.5 + 0.5.
[[nodiscard]] std::vector<unsigned char> derive_normal_map(
    const Heightmap& map, float max_height, float world_size);

// Bilinear height sample in metres at a normalized [0, 1] coordinate.
[[nodiscard]] float sample_height(
    const Heightmap& map, float u, float v, float max_height) noexcept;

}  // namespace drone::render
