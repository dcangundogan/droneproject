#include "render/assets/gltf.hpp"

#include "render/coords.hpp"

#define CGLTF_IMPLEMENTATION
#include <cgltf.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace drone::render {
namespace {

using GltfPtr = std::unique_ptr<cgltf_data, decltype(&cgltf_free)>;

[[nodiscard]] std::string result_name(cgltf_result result) {
    switch (result) {
        case cgltf_result_success: return "success";
        case cgltf_result_data_too_short: return "data too short";
        case cgltf_result_unknown_format: return "unknown format";
        case cgltf_result_invalid_json: return "invalid JSON";
        case cgltf_result_invalid_gltf: return "invalid glTF";
        case cgltf_result_invalid_options: return "invalid options";
        case cgltf_result_file_not_found: return "file not found";
        case cgltf_result_io_error: return "I/O error";
        case cgltf_result_out_of_memory: return "out of memory";
        case cgltf_result_legacy_gltf: return "legacy glTF";
        default: return "unknown error";
    }
}

[[nodiscard]] std::string name_or_empty(const char* name) {
    return name == nullptr ? std::string{} : std::string{name};
}

[[nodiscard]] std::string three_node_name(std::string_view name) {
    // Three's GLTFLoader passes node names through PropertyBinding's sanitizer;
    // this is why rotor_indices.json says `default012` while the Blender GLB
    // stores `default.012`. Mirrors viewer gltfWalker.ts:70-96 inputs.
    std::string result;
    result.reserve(name.size());
    for (const char value : name) {
        switch (value) {
            case '[':
            case ']':
            case '.':
            case ':':
            case '/':
                break;
            case ' ':
            case '\t':
            case '\r':
            case '\n':
                result.push_back('_');
                break;
            default:
                result.push_back(value);
                break;
        }
    }
    return result;
}

[[nodiscard]] const cgltf_accessor* attribute(
    const cgltf_primitive& primitive,
    cgltf_attribute_type type,
    cgltf_int set_index = 0
) noexcept {
    for (cgltf_size index = 0; index < primitive.attributes_count; ++index) {
        const cgltf_attribute& candidate = primitive.attributes[index];
        if (candidate.type == type && candidate.index == set_index) {
            return candidate.data;
        }
    }
    return nullptr;
}

[[nodiscard]] glm::mat4 world_matrix(const cgltf_node& node) noexcept {
    std::array<cgltf_float, 16> raw{};
    cgltf_node_transform_world(&node, raw.data());
    glm::mat4 result{1.0F};
    for (std::size_t column = 0; column < 4; ++column) {
        for (std::size_t row = 0; row < 4; ++row) {
            result[column][row] = raw[column * 4 + row];
        }
    }
    return result;
}

struct PrimitiveGeometry {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
};

[[nodiscard]] std::optional<PrimitiveGeometry> read_primitive(
    const cgltf_primitive& primitive,
    const glm::mat4& transform,
    std::vector<std::string>& warnings,
    std::string_view node_name
) {
    if (primitive.type != cgltf_primitive_type_triangles) {
        warnings.emplace_back("node '" + std::string{node_name} +
                              "': skipped non-triangle primitive");
        return std::nullopt;
    }

    const cgltf_accessor* positions =
        attribute(primitive, cgltf_attribute_type_position);
    if (positions == nullptr) {
        warnings.emplace_back("node '" + std::string{node_name} +
                              "': skipped mesh without POSITION");
        return std::nullopt;
    }

    const cgltf_accessor* normals =
        attribute(primitive, cgltf_attribute_type_normal);
    const cgltf_accessor* texcoords =
        attribute(primitive, cgltf_attribute_type_texcoord);
    const glm::mat3 normal_transform =
        glm::transpose(glm::inverse(glm::mat3{transform}));

    PrimitiveGeometry geometry;
    geometry.vertices.resize(positions->count);
    for (cgltf_size index = 0; index < positions->count; ++index) {
        std::array<cgltf_float, 3> value{};
        if (!cgltf_accessor_read_float(positions, index, value.data(), value.size())) {
            warnings.emplace_back("node '" + std::string{node_name} +
                                  "': failed to read POSITION accessor");
            return std::nullopt;
        }

        MeshVertex& vertex = geometry.vertices[index];
        vertex.position = glm::vec3{
            transform * glm::vec4{value[0], value[1], value[2], 1.0F}};

        if (normals != nullptr && index < normals->count) {
            if (!cgltf_accessor_read_float(
                    normals, index, value.data(), value.size())) {
                warnings.emplace_back("node '" + std::string{node_name} +
                                      "': failed to read NORMAL accessor");
                return std::nullopt;
            }
            const glm::vec3 transformed =
                normal_transform * glm::vec3{value[0], value[1], value[2]};
            const float magnitude = glm::length(transformed);
            if (magnitude > 0.0F) {
                vertex.normal = transformed / magnitude;
            }
        }

        if (texcoords != nullptr && index < texcoords->count) {
            std::array<cgltf_float, 2> uv{};
            if (!cgltf_accessor_read_float(
                    texcoords, index, uv.data(), uv.size())) {
                warnings.emplace_back("node '" + std::string{node_name} +
                                      "': failed to read TEXCOORD_0 accessor");
                return std::nullopt;
            }
            vertex.uv = {uv[0], uv[1]};
        }
    }

    const cgltf_size index_count =
        primitive.indices == nullptr ? positions->count : primitive.indices->count;
    if (index_count % 3 != 0) {
        warnings.emplace_back("node '" + std::string{node_name} +
                              "': triangle index count is not divisible by three");
        return std::nullopt;
    }
    geometry.indices.reserve(index_count);
    for (cgltf_size index = 0; index < index_count; ++index) {
        const cgltf_size source = primitive.indices == nullptr
            ? index
            : cgltf_accessor_read_index(primitive.indices, index);
        if (source >= positions->count ||
            source > std::numeric_limits<std::uint32_t>::max()) {
            warnings.emplace_back("node '" + std::string{node_name} +
                                  "': primitive contains an invalid index");
            return std::nullopt;
        }
        geometry.indices.push_back(static_cast<std::uint32_t>(source));
    }
    return geometry;
}

void set_material(MaterialGroup& group, const cgltf_material* material) {
    if (material == nullptr) {
        return;
    }
    group.double_sided = material->double_sided != 0;
    if (!material->has_pbr_metallic_roughness) {
        return;
    }
    const auto& pbr = material->pbr_metallic_roughness;
    group.base_color = {
        pbr.base_color_factor[0], pbr.base_color_factor[1],
        pbr.base_color_factor[2], pbr.base_color_factor[3]};
    group.metallic = pbr.metallic_factor;
    group.roughness = pbr.roughness_factor;
    const cgltf_texture* texture = pbr.base_color_texture.texture;
    if (texture != nullptr && texture->image != nullptr &&
        texture->image->uri != nullptr) {
        group.base_color_texture = texture->image->uri;
    }
}

void append_geometry(
    std::vector<MeshVertex>& destination_vertices,
    std::vector<std::uint32_t>& destination_indices,
    PrimitiveGeometry geometry
) {
    constexpr auto max_index =
        static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
    if (geometry.vertices.size() > max_index ||
        destination_vertices.size() > max_index - geometry.vertices.size()) {
        throw std::runtime_error("merged glTF mesh exceeds 32-bit index capacity");
    }
    const auto base = static_cast<std::uint32_t>(destination_vertices.size());
    destination_vertices.insert(
        destination_vertices.end(),
        std::make_move_iterator(geometry.vertices.begin()),
        std::make_move_iterator(geometry.vertices.end()));
    destination_indices.reserve(destination_indices.size() + geometry.indices.size());
    for (const std::uint32_t index : geometry.indices) {
        destination_indices.push_back(base + index);
    }
}

void expand_bounds(
    glm::vec3 point,
    glm::vec3& minimum,
    glm::vec3& maximum,
    bool& has_bounds
) noexcept {
    if (!has_bounds) {
        minimum = point;
        maximum = point;
        has_bounds = true;
        return;
    }
    minimum = glm::min(minimum, point);
    maximum = glm::max(maximum, point);
}

struct Loader {
    const std::vector<std::string>& rotor_names;
    const std::set<std::string>& blocked_materials;
    LoadedModel result;
    std::map<std::string, std::size_t> body_groups;
    bool has_bounds = false;

    Loader(
        const std::vector<std::string>& rotor_names_in,
        const std::set<std::string>& blocked_materials_in
    ) : rotor_names(rotor_names_in), blocked_materials(blocked_materials_in) {}

    [[nodiscard]] std::optional<std::string> rotor_name(
        std::string_view raw_node_name
    ) const {
        const std::string normalized = three_node_name(raw_node_name);
        const auto match = std::find_if(
            rotor_names.begin(), rotor_names.end(),
            [&](const std::string& candidate) {
                return candidate == raw_node_name || candidate == normalized;
            });
        if (match == rotor_names.end()) {
            return std::nullopt;
        }
        return *match;
    }

    void visit(const cgltf_node& node) {
        const std::string node_name = name_or_empty(node.name);
        if (node.mesh != nullptr) {
            if (node.skin != nullptr) {
                result.warnings.emplace_back("node '" + node_name +
                                             "': skipped skinned mesh");
            } else if (const auto rotor = rotor_name(node_name); rotor.has_value()) {
                load_rotor(node, *rotor);
            } else {
                load_body(node, node_name);
            }
        }
        for (cgltf_size index = 0; index < node.children_count; ++index) {
            if (node.children[index] != nullptr) {
                visit(*node.children[index]);
            }
        }
    }

    void load_body(const cgltf_node& node, const std::string& node_name) {
        // viewer gltfWalker.ts bakes node-local transforms before merging;
        // gltf_basis() is applied last to make all returned geometry z-up.
        const glm::mat4 transform = gltf_basis() * world_matrix(node);
        for (cgltf_size index = 0; index < node.mesh->primitives_count; ++index) {
            const cgltf_primitive& primitive = node.mesh->primitives[index];
            const std::string material_name = primitive.material == nullptr
                ? std::string{}
                : name_or_empty(primitive.material->name);
            if (blocked_materials.contains(material_name)) {
                continue;
            }
            auto geometry = read_primitive(
                primitive, transform, result.warnings, node_name);
            if (!geometry.has_value()) {
                continue;
            }
            for (const MeshVertex& vertex : geometry->vertices) {
                expand_bounds(vertex.position, result.bbox_min, result.bbox_max,
                              has_bounds);
            }

            auto [entry, inserted] =
                body_groups.try_emplace(material_name, result.body.size());
            if (inserted) {
                MaterialGroup group;
                group.material_name = material_name;
                set_material(group, primitive.material);
                result.body.push_back(std::move(group));
            }
            MaterialGroup& group = result.body[entry->second];
            append_geometry(group.vertices, group.indices, std::move(*geometry));
        }
    }

    void load_rotor(const cgltf_node& node, const std::string& node_name) {
        const glm::mat4 transform = gltf_basis() * world_matrix(node);
        RotorGroup rotor;
        rotor.node_name = node_name;
        for (cgltf_size index = 0; index < node.mesh->primitives_count; ++index) {
            auto geometry = read_primitive(
                node.mesh->primitives[index], transform,
                result.warnings, node_name);
            if (geometry.has_value()) {
                append_geometry(
                    rotor.vertices, rotor.indices, std::move(*geometry));
            }
        }
        if (rotor.vertices.empty()) {
            result.warnings.emplace_back("rotor node '" + node_name +
                                         "' has no usable geometry");
            return;
        }

        glm::vec3 minimum = rotor.vertices.front().position;
        glm::vec3 maximum = minimum;
        for (const MeshVertex& vertex : rotor.vertices) {
            minimum = glm::min(minimum, vertex.position);
            maximum = glm::max(maximum, vertex.position);
            expand_bounds(vertex.position, result.bbox_min, result.bbox_max,
                          has_bounds);
        }
        rotor.local_position = (minimum + maximum) * 0.5F;
        for (MeshVertex& vertex : rotor.vertices) {
            vertex.position -= rotor.local_position;
        }
        result.rotors.push_back(std::move(rotor));
    }
};

[[nodiscard]] std::string normalized_extension(std::string_view extension) {
    std::string result{extension};
    if (!result.empty() && result.front() == '.') {
        result.erase(result.begin());
    }
    std::transform(result.begin(), result.end(), result.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return result == "glb" ? result : "gltf";
}

}  // namespace

LoadedModel load_model(
    const std::filesystem::path& path,
    const std::vector<std::string>& rotor_names,
    const std::set<std::string>& blocked_materials
) {
    cgltf_options options{};
    cgltf_data* raw_data = nullptr;
    const std::string filename = path.string();
    cgltf_result status = cgltf_parse_file(&options, filename.c_str(), &raw_data);
    GltfPtr data{raw_data, &cgltf_free};
    if (status != cgltf_result_success) {
        throw std::runtime_error(
            "failed to parse glTF '" + filename + "': " + result_name(status));
    }

    status = cgltf_load_buffers(&options, data.get(), filename.c_str());
    if (status != cgltf_result_success) {
        throw std::runtime_error(
            "failed to load glTF buffers for '" + filename + "': " +
            result_name(status));
    }
    status = cgltf_validate(data.get());
    if (status != cgltf_result_success) {
        throw std::runtime_error(
            "failed to validate glTF '" + filename + "': " + result_name(status));
    }

    Loader loader{rotor_names, blocked_materials};
    const cgltf_scene* scene = data->scene;
    if (scene == nullptr && data->scenes_count > 0) {
        scene = &data->scenes[0];
    }
    if (scene != nullptr) {
        for (cgltf_size index = 0; index < scene->nodes_count; ++index) {
            if (scene->nodes[index] != nullptr) {
                loader.visit(*scene->nodes[index]);
            }
        }
    } else {
        for (cgltf_size index = 0; index < data->nodes_count; ++index) {
            if (data->nodes[index].parent == nullptr) {
                loader.visit(data->nodes[index]);
            }
        }
    }
    for (const std::string& rotor_name : rotor_names) {
        const bool found = std::any_of(
            loader.result.rotors.begin(), loader.result.rotors.end(),
            [&](const RotorGroup& rotor) { return rotor.node_name == rotor_name; });
        if (!found) {
            loader.result.warnings.emplace_back(
                "rotor '" + rotor_name +
                "' listed in rotor_indices.json but not found in scene");
        }
    }
    return std::move(loader.result);
}

const std::set<std::string>& blocked_materials_for(std::string_view subtype) {
    // viewer/src/data/assets/obstacleLoader.ts:214-229.
    static const std::set<std::string> house{
        "Stairs",
        "Trash bin",
        "Bench",
        "Bench arm rests",
        "Street lamp",
        "Street lamp base",
        "Door",
        "Door handles",
        "Utility box",
        "Ventilator detail",
        "Ground",
        "Material",
    };
    static const std::set<std::string> empty;
    return subtype == "house" ? house : empty;
}

std::optional<std::filesystem::path> resolve_variant_path(
    const std::filesystem::path& folder,
    int variant_index,
    int variant_count,
    std::string_view preferred_extension
) {
    if (variant_count <= 0 || variant_index < 0 ||
        variant_index >= variant_count) {
        return std::nullopt;
    }

    const std::string preferred = normalized_extension(preferred_extension);
    const std::string fallback = preferred == "glb" ? "gltf" : "glb";
    const std::string stem = variant_count == 1
        ? "scene"
        : "variant-" + std::to_string(variant_index);
    for (const std::string& extension : {preferred, fallback}) {
        const std::filesystem::path candidate =
            folder / (stem + "." + extension);
        std::error_code error;
        if (std::filesystem::is_regular_file(candidate, error) && !error) {
            return candidate;
        }
    }
    return std::nullopt;
}

}  // namespace drone::render
