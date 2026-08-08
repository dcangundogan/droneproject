#include "render/drone_mesh.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <stdexcept>

namespace drone::render {
namespace {

[[nodiscard]] std::uint32_t checked_base(std::size_t size) {
    if (size > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
        throw std::runtime_error("drone mesh exceeds 32-bit index capacity");
    }
    return static_cast<std::uint32_t>(size);
}

[[nodiscard]] DroneSurfaceVertex surface_vertex(
    const MeshVertex& source,
    float scale,
    glm::vec4 base_color,
    float metallic,
    float roughness) noexcept {
    return {source.position * scale, source.normal, base_color,
            metallic, roughness};
}

void append_material_box(
    DroneBodyMesh& result, const MaterialGroup& group, float scale) {
    if (group.vertices.empty()) return;
    glm::vec3 minimum = group.vertices.front().position * scale;
    glm::vec3 maximum = minimum;
    for (const MeshVertex& vertex : group.vertices) {
        const glm::vec3 position = vertex.position * scale;
        minimum = glm::min(minimum, position);
        maximum = glm::max(maximum, position);
    }
    const glm::vec3 extent = maximum - minimum;
    if (extent.x <= 1e-6F || extent.y <= 1e-6F || extent.z <= 1e-6F) return;

    const std::array<glm::vec3, 8> corners{{
        {minimum.x, minimum.y, minimum.z}, {maximum.x, minimum.y, minimum.z},
        {maximum.x, maximum.y, minimum.z}, {minimum.x, maximum.y, minimum.z},
        {minimum.x, minimum.y, maximum.z}, {maximum.x, minimum.y, maximum.z},
        {maximum.x, maximum.y, maximum.z}, {minimum.x, maximum.y, maximum.z}}};
    struct Face { std::array<int, 4> corner; glm::vec3 normal; };
    const std::array<Face, 6> faces{{
        {{{0, 3, 2, 1}}, {0.0F, 0.0F, -1.0F}},
        {{{4, 5, 6, 7}}, {0.0F, 0.0F, 1.0F}},
        {{{0, 1, 5, 4}}, {0.0F, -1.0F, 0.0F}},
        {{{3, 7, 6, 2}}, {0.0F, 1.0F, 0.0F}},
        {{{0, 4, 7, 3}}, {-1.0F, 0.0F, 0.0F}},
        {{{1, 2, 6, 5}}, {1.0F, 0.0F, 0.0F}},
    }};
    for (const Face& face : faces) {
        const std::uint32_t base = checked_base(result.vertices.size());
        for (const int corner : face.corner) {
            result.vertices.push_back({
                corners[static_cast<std::size_t>(corner)], face.normal,
                group.base_color, group.metallic, group.roughness});
        }
        result.indices.insert(result.indices.end(), {
            base, base + 1, base + 2, base, base + 2, base + 3});
    }
}

}  // namespace

DroneBodyMesh build_drone_body(
    const LoadedModel& model, float scale, std::size_t triangle_stride) {
    DroneBodyMesh result;
    triangle_stride = std::max<std::size_t>(triangle_stride, 1);
    for (const MaterialGroup& group : model.body) {
        if (triangle_stride > 1) {
            // No authored L1 ships with the retired viewer. A per-material
            // box proxy preserves the model's silhouette and paint regions at
            // a few dozen triangles instead of replaying the 241k-triangle L0.
            append_material_box(result, group, scale);
            continue;
        }
        const std::uint32_t base = checked_base(result.vertices.size());
        result.vertices.reserve(result.vertices.size() + group.vertices.size());
        for (const MeshVertex& vertex : group.vertices) {
            result.vertices.push_back(surface_vertex(
                vertex, scale, group.base_color, group.metallic, group.roughness));
        }
        const std::size_t triangle_count = group.indices.size() / 3;
        result.indices.reserve(result.indices.size() + triangle_count * 3);
        for (std::size_t triangle = 0; triangle < triangle_count; ++triangle) {
            const std::size_t first = triangle * 3;
            result.indices.push_back(base + group.indices[first]);
            result.indices.push_back(base + group.indices[first + 1]);
            result.indices.push_back(base + group.indices[first + 2]);
        }
    }
    return result;
}

DroneRotorMesh build_drone_rotors(const LoadedModel& model, float scale) {
    DroneRotorMesh result;
    for (std::size_t rotor_index = 0; rotor_index < model.rotors.size();
         ++rotor_index) {
        const RotorGroup& rotor = model.rotors[rotor_index];
        const std::uint32_t base = checked_base(result.vertices.size());
        const float direction = rotor_index % 2 == 0 ? 1.0F : -1.0F;
        const glm::vec3 offset = rotor.local_position * scale;
        result.vertices.reserve(result.vertices.size() + rotor.vertices.size());
        for (const MeshVertex& vertex : rotor.vertices) {
            // The source propellers are dark composite. RotorGroup predates R2
            // and intentionally has no material buckets, so preserve that
            // appearance as one baked material in the combined rotor draw.
            DroneRotorVertex output;
            output.surface = surface_vertex(
                vertex, scale, glm::vec4{0.035F, 0.04F, 0.045F, 1.0F},
                0.05F, 0.35F);
            output.local_offset = offset;
            output.spin_direction = direction;
            result.vertices.push_back(output);
        }
        result.indices.reserve(result.indices.size() + rotor.indices.size());
        for (const std::uint32_t index : rotor.indices) {
            result.indices.push_back(base + index);
        }
    }
    return result;
}

}  // namespace drone::render
