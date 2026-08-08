#pragma once

#include "render/assets/manifests.hpp"
#include "sim/obstacles.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace drone::render {

struct SkyManifest {
    std::string hdr;
    float exposure = 1.0F;
    float sun_azimuth_deg = 33.69F;
    float sun_elevation_deg = 55.49F;
};

struct LightingManifest {
    std::array<float, 3> sun_color{{1.0F, 1.0F, 1.0F}};
    float sun_intensity = 1.0F;
    std::array<float, 3> ambient_color{{1.0F, 1.0F, 1.0F}};
    float ambient_intensity = 0.1F;
    float fog_density = 0.0F;
    std::array<float, 3> fog_color{{0.031F, 0.031F, 0.063F}};
};

struct SpawnManifest {
    std::array<float, 2> minimum{{-30.0F, -30.0F}};
    std::array<float, 2> maximum{{30.0F, 30.0F}};
    float default_altitude = 8.0F;
};

struct EnvironmentPack {
    std::string id;
    std::string name;
    int version = 1;
    std::filesystem::path directory;
    TerrainManifest terrain;
    SkyManifest sky;
    LightingManifest lighting;
    ObstacleManifest obstacles;
    SpawnManifest spawn;
    std::vector<Obstacle> obstacle_placements;
};

// Parse failures are std::invalid_argument. The directory is retained so all
// asset paths remain relative to the pack that declared them.
[[nodiscard]] EnvironmentPack parse_environment_pack(
    std::string_view json, const std::filesystem::path& directory,
    std::string id = {});

// Loads <directory>/pack.json and verifies every referenced asset exists.
[[nodiscard]] EnvironmentPack load_environment_pack(
    const std::filesystem::path& directory);

// Canonical writer used by the editor. Saving in place is atomic; Save As
// rebases immutable asset references to the new sibling pack directory.
[[nodiscard]] std::string serialize_environment_pack(
    const EnvironmentPack& pack, bool pretty = true);
void save_environment_pack(const EnvironmentPack& pack);
[[nodiscard]] EnvironmentPack save_environment_pack_as(
    const EnvironmentPack& pack, const std::filesystem::path& directory,
    std::string name);

// Returns directories containing a pack.json, ordered by stable directory id.
[[nodiscard]] std::vector<std::filesystem::path> discover_environment_packs(
    const std::filesystem::path& environments_directory);

// Resolves a relative pack asset path and rejects paths escaping the shared
// environments directory. Sibling packs may deliberately share immutable
// assets without copying large GLB/HDR files.
[[nodiscard]] std::filesystem::path resolve_environment_asset(
    const EnvironmentPack& pack, std::string_view relative_path);

[[nodiscard]] std::array<float, 3> environment_sun_direction(
    const SkyManifest& sky) noexcept;

}  // namespace drone::render
