#pragma once

#include <array>
#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace drone::render {

struct VariantOverride {
    float scale = 1.0F;
    // The asset manifests use the retired Three.js viewer's y-up space.
    std::array<float, 3> offset{{0.0F, 0.0F, 0.0F}};
    float yaw_deg = 0.0F;
};

enum class ObstacleSizing { intrinsic, wire, fit };

struct ObstacleSubtypeEntry {
    std::string folder;
    float scale = 1.0F;
    int variants = 1;
    ObstacleSizing sizing = ObstacleSizing::intrinsic;
    std::string extension = "gltf";
    std::vector<VariantOverride> variant_overrides;
};

struct ObstacleManifest {
    std::map<std::string, ObstacleSubtypeEntry> subtypes;
};

struct TerrainManifest {
    float world_size = 400.0F;
    float max_height = 2.0F;
    int segments = 128;
    std::string heightmap;
    std::string albedo;
    float albedo_repeat = 1.0F;
};

struct DroneModelEntry {
    std::string gltf;
    std::string rotor_indices;
    float scale = 1.0F;
};

struct DroneManifest {
    std::string active;
    std::map<std::string, DroneModelEntry> models;
};

// Manifest parse failures are reported as std::invalid_argument.
[[nodiscard]] ObstacleManifest parse_obstacle_manifest(std::string_view json);
[[nodiscard]] TerrainManifest parse_terrain_manifest(std::string_view json);
[[nodiscard]] DroneManifest parse_drone_manifest(std::string_view json);
[[nodiscard]] std::vector<std::string> parse_rotor_indices(std::string_view json);

// File access failures are reported as std::runtime_error.
[[nodiscard]] std::string read_text_file(const std::filesystem::path& path);

}  // namespace drone::render
