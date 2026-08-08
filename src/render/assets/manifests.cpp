#include "render/assets/manifests.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <picojson.h>

namespace drone::render {
namespace {

[[noreturn]] void malformed(const std::string& message) {
    throw std::invalid_argument(message);
}

[[nodiscard]] picojson::value parse_json(
    std::string_view json,
    const std::string& label
) {
    picojson::value root;
    std::string error;
    auto cursor = picojson::parse(root, json.begin(), json.end(), &error);
    while (cursor != json.end() &&
           (*cursor == ' ' || *cursor == '\t' || *cursor == '\r' || *cursor == '\n')) {
        ++cursor;
    }
    if (!error.empty() || cursor != json.end()) {
        malformed(label + " is not valid JSON" + (error.empty() ? "" : ": " + error));
    }
    return root;
}

[[nodiscard]] const picojson::object* object_value(
    const picojson::value& value,
    std::string label
) {
    if (!value.is<picojson::object>()) {
        malformed(label + " must be an object");
    }
    return &value.get<picojson::object>();
}

[[nodiscard]] const picojson::array* array_value(
    const picojson::value& value,
    std::string label
) {
    if (!value.is<picojson::array>()) {
        malformed(label + " must be an array");
    }
    return &value.get<picojson::array>();
}

[[nodiscard]] const picojson::value& member(
    const picojson::object& object,
    const char* key,
    std::string label
) {
    const auto found = object.find(key);
    if (found == object.end()) {
        malformed(label + " is missing key '" + key + "'");
    }
    return found->second;
}

[[nodiscard]] const picojson::value* optional_member(
    const picojson::object& object,
    const char* key
) noexcept {
    const auto found = object.find(key);
    return found == object.end() ? nullptr : &found->second;
}

[[nodiscard]] std::string string_value(
    const picojson::value& value,
    const std::string& label
) {
    if (!value.is<std::string>()) {
        malformed(label + " must be a string");
    }
    const auto& result = value.get<std::string>();
    if (result.empty()) {
        malformed(label + " must not be empty");
    }
    return result;
}

[[nodiscard]] double number_value(
    const picojson::value& value,
    const std::string& label
) {
    if (!value.is<double>()) {
        malformed(label + " must be a number");
    }
    const double result = value.get<double>();
    if (!std::isfinite(result)) {
        malformed(label + " must be finite");
    }
    return result;
}

[[nodiscard]] float float_value(
    const picojson::value& value,
    const std::string& label
) {
    const double number = number_value(value, label);
    if (number < -static_cast<double>(std::numeric_limits<float>::max()) ||
        number > static_cast<double>(std::numeric_limits<float>::max())) {
        malformed(label + " is outside the float range");
    }
    return static_cast<float>(number);
}

[[nodiscard]] int integer_value(
    const picojson::value& value,
    const std::string& label
) {
    const double number = number_value(value, label);
    if (number < static_cast<double>(std::numeric_limits<int>::min()) ||
        number > static_cast<double>(std::numeric_limits<int>::max()) ||
        number != std::trunc(number)) {
        malformed(label + " must be an integer in range");
    }
    return static_cast<int>(number);
}

[[nodiscard]] float positive_float(
    const picojson::value& value,
    const std::string& label
) {
    const float result = float_value(value, label);
    if (result <= 0.0F) {
        malformed(label + " must be positive");
    }
    return result;
}

[[nodiscard]] VariantOverride parse_variant_override(
    const picojson::value& value,
    const std::string& label
) {
    const auto& object = *object_value(value, label);
    VariantOverride result;

    if (const auto* scale = optional_member(object, "scale")) {
        result.scale = positive_float(*scale, label + ".scale");
    }
    if (const auto* offset = optional_member(object, "offset")) {
        const auto& values = *array_value(*offset, label + ".offset");
        if (values.size() != result.offset.size()) {
            malformed(label + ".offset must contain exactly three numbers");
        }
        for (std::size_t index = 0; index < values.size(); ++index) {
            result.offset[index] = float_value(
                values[index], label + ".offset[" + std::to_string(index) + "]"
            );
        }
    }
    if (const auto* yaw = optional_member(object, "yawDeg")) {
        result.yaw_deg = float_value(*yaw, label + ".yawDeg");
    }
    return result;
}

[[nodiscard]] ObstacleSizing parse_sizing(
    const picojson::value& value,
    const std::string& label
) {
    const std::string sizing = string_value(value, label);
    if (sizing == "intrinsic") return ObstacleSizing::intrinsic;
    if (sizing == "wire") return ObstacleSizing::wire;
    if (sizing == "fit") return ObstacleSizing::fit;
    malformed(label + " has unknown value '" + sizing + "'");
}

}  // namespace

ObstacleManifest parse_obstacle_manifest(std::string_view json) {
    const picojson::value root = parse_json(json, "obstacle manifest");
    const auto& root_object = *object_value(root, "obstacle manifest root");
    const auto& subtypes = *object_value(
        member(root_object, "subtypes", "obstacle manifest"),
        "obstacle manifest.subtypes"
    );
    if (subtypes.empty()) {
        malformed("obstacle manifest.subtypes must not be empty");
    }

    ObstacleManifest result;
    for (const auto& [name, subtype_value] : subtypes) {
        if (name.empty()) {
            malformed("obstacle subtype name must not be empty");
        }
        const std::string label = "obstacle subtype '" + name + "'";
        const auto& subtype = *object_value(subtype_value, label);

        ObstacleSubtypeEntry entry;
        entry.folder = string_value(member(subtype, "folder", label), label + ".folder");
        if (const auto* scale = optional_member(subtype, "scale")) {
            entry.scale = positive_float(*scale, label + ".scale");
        }
        if (const auto* variants = optional_member(subtype, "variants")) {
            entry.variants = integer_value(*variants, label + ".variants");
        }
        if (entry.variants < 1) {
            malformed(label + ".variants must be at least one");
        }
        if (const auto* sizing = optional_member(subtype, "sizing")) {
            entry.sizing = parse_sizing(*sizing, label + ".sizing");
        }
        if (const auto* extension = optional_member(subtype, "extension")) {
            entry.extension = string_value(*extension, label + ".extension");
        }

        if (const auto* overrides = optional_member(subtype, "variantOverrides")) {
            const auto& override_array = *array_value(*overrides, label + ".variantOverrides");
            if (override_array.size() > static_cast<std::size_t>(entry.variants)) {
                malformed(label + ".variantOverrides has more entries than variants");
            }
            entry.variant_overrides.reserve(static_cast<std::size_t>(entry.variants));
            for (std::size_t index = 0; index < override_array.size(); ++index) {
                entry.variant_overrides.push_back(parse_variant_override(
                    override_array[index],
                    label + ".variantOverrides[" + std::to_string(index) + "]"
                ));
            }
        }
        entry.variant_overrides.resize(static_cast<std::size_t>(entry.variants));
        result.subtypes.emplace(name, std::move(entry));
    }
    return result;
}

TerrainManifest parse_terrain_manifest(std::string_view json) {
    const picojson::value root = parse_json(json, "terrain manifest");
    const auto& object = *object_value(root, "terrain manifest root");

    TerrainManifest result;
    result.world_size = positive_float(
        member(object, "worldSize", "terrain manifest"), "terrain manifest.worldSize"
    );
    result.max_height = float_value(
        member(object, "maxHeight", "terrain manifest"), "terrain manifest.maxHeight"
    );
    if (result.max_height < 0.0F) {
        malformed("terrain manifest.maxHeight must be non-negative");
    }
    result.segments = integer_value(
        member(object, "segments", "terrain manifest"), "terrain manifest.segments"
    );
    if (result.segments < 1) {
        malformed("terrain manifest.segments must be at least one");
    }
    result.heightmap = string_value(
        member(object, "heightmap", "terrain manifest"), "terrain manifest.heightmap"
    );
    result.albedo = string_value(
        member(object, "albedo", "terrain manifest"), "terrain manifest.albedo"
    );
    if (const auto* repeat = optional_member(object, "albedoRepeat")) {
        result.albedo_repeat = positive_float(*repeat, "terrain manifest.albedoRepeat");
    }
    return result;
}

DroneManifest parse_drone_manifest(std::string_view json) {
    const picojson::value root = parse_json(json, "drone manifest");
    const auto& object = *object_value(root, "drone manifest root");

    DroneManifest result;
    result.active = string_value(
        member(object, "active", "drone manifest"), "drone manifest.active"
    );
    const auto& models = *object_value(
        member(object, "models", "drone manifest"), "drone manifest.models"
    );
    if (models.empty()) {
        malformed("drone manifest.models must not be empty");
    }

    for (const auto& [name, model_value] : models) {
        if (name.empty()) {
            malformed("drone model name must not be empty");
        }
        const std::string label = "drone model '" + name + "'";
        const auto& model = *object_value(model_value, label);
        DroneModelEntry entry;
        entry.gltf = string_value(member(model, "gltf", label), label + ".gltf");
        entry.rotor_indices = string_value(
            member(model, "rotorIndices", label), label + ".rotorIndices"
        );
        if (const auto* scale = optional_member(model, "scale")) {
            entry.scale = positive_float(*scale, label + ".scale");
        }
        result.models.emplace(name, std::move(entry));
    }
    if (!result.models.contains(result.active)) {
        malformed("drone manifest.active does not name a declared model");
    }
    return result;
}

std::vector<std::string> parse_rotor_indices(std::string_view json) {
    const picojson::value root = parse_json(json, "rotor indices");
    const auto& object = *object_value(root, "rotor indices root");
    const auto& rotors = *array_value(
        member(object, "rotors", "rotor indices"), "rotor indices.rotors"
    );

    std::vector<std::string> result;
    result.reserve(rotors.size());
    for (std::size_t index = 0; index < rotors.size(); ++index) {
        result.push_back(string_value(
            rotors[index], "rotor indices.rotors[" + std::to_string(index) + "]"
        ));
    }
    return result;
}

std::string read_text_file(const std::filesystem::path& path) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("cannot open asset manifest: " + path.string());
    }
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    if (stream.bad()) {
        throw std::runtime_error("failed while reading asset manifest: " + path.string());
    }
    return buffer.str();
}

}  // namespace drone::render
