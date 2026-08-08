#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace drone::render {

struct MeshVertex {
    glm::vec3 position{};
    glm::vec3 normal{};
    glm::vec2 uv{};
};

struct MaterialGroup {
    std::string material_name;
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    glm::vec4 base_color{1.0F};
    float metallic = 1.0F;
    float roughness = 1.0F;
    std::string base_color_texture;
    bool double_sided = false;
};

struct RotorGroup {
    std::string node_name;
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    glm::vec3 local_position{};
};

struct LoadedModel {
    std::vector<MaterialGroup> body;
    std::vector<RotorGroup> rotors;
    glm::vec3 bbox_min{};
    glm::vec3 bbox_max{};
    std::vector<std::string> warnings;
};

// `rotor_names` come from rotor_indices.json; empty means every mesh is body.
// Materials in `blocked_materials` are discarded before body meshes are merged.
// Throws std::runtime_error when the file cannot be parsed or loaded at all.
[[nodiscard]] LoadedModel load_model(
    const std::filesystem::path& path,
    const std::vector<std::string>& rotor_names,
    const std::set<std::string>& blocked_materials
);

// Ported from viewer/src/data/assets/obstacleLoader.ts:214-229.
[[nodiscard]] const std::set<std::string>& blocked_materials_for(
    std::string_view subtype
);

// Resolves scene.<ext> for a single variant, otherwise variant-<i>.<ext>.
// The requested extension is tried first and the other glTF format second.
[[nodiscard]] std::optional<std::filesystem::path> resolve_variant_path(
    const std::filesystem::path& folder,
    int variant_index,
    int variant_count,
    std::string_view preferred_extension
);

}  // namespace drone::render
