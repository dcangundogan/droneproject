#pragma once

#include "render/assets/gltf.hpp"

#include <cstdint>
#include <vector>

#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

namespace drone::render {

struct DroneSurfaceVertex {
    glm::vec3 position{};
    glm::vec3 normal{};
    glm::vec4 base_color{1.0F};
    float metallic = 0.0F;
    float roughness = 1.0F;
};

struct DroneBodyMesh {
    std::vector<DroneSurfaceVertex> vertices;
    std::vector<std::uint32_t> indices;
};

struct DroneRotorVertex {
    DroneSurfaceVertex surface;
    glm::vec3 local_offset{};
    float spin_direction = 1.0F;
};

struct DroneRotorMesh {
    std::vector<DroneRotorVertex> vertices;
    std::vector<std::uint32_t> indices;
};

// Merges every glTF material bucket into one GPU geometry. Material factors
// are baked per vertex, preserving one body draw per LOD.
[[nodiscard]] DroneBodyMesh build_drone_body(
    const LoadedModel& model, float scale, std::size_t triangle_stride = 1);

// Combines all four rotor nodes into one geometry. The node index supplies the
// alternating +/- spin direction used by the original viewer.
[[nodiscard]] DroneRotorMesh build_drone_rotors(
    const LoadedModel& model, float scale);

}  // namespace drone::render
