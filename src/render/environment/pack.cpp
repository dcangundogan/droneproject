#include "render/environment/pack.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <picojson.h>

namespace drone::render {
namespace {

[[noreturn]] void malformed(const std::string& message) {
    throw std::invalid_argument("environment pack " + message);
}

[[nodiscard]] picojson::value parse_json(std::string_view json) {
    picojson::value root;
    std::string error;
    auto cursor = picojson::parse(root, json.begin(), json.end(), &error);
    while (cursor != json.end() &&
           (*cursor == ' ' || *cursor == '\t' || *cursor == '\r' || *cursor == '\n')) {
        ++cursor;
    }
    if (!error.empty() || cursor != json.end() || !root.is<picojson::object>()) {
        malformed("is not valid JSON" + (error.empty() ? std::string{} : ": " + error));
    }
    return root;
}

[[nodiscard]] const picojson::value& member(
    const picojson::object& object, const char* key, std::string label) {
    const auto found = object.find(key);
    if (found == object.end()) malformed(label + " is missing key '" + key + "'");
    return found->second;
}

[[nodiscard]] const picojson::value* optional_member(
    const picojson::object& object, const char* key) noexcept {
    const auto found = object.find(key);
    return found == object.end() ? nullptr : &found->second;
}

[[nodiscard]] const picojson::object* object_value(
    const picojson::value& value, std::string label) {
    if (!value.is<picojson::object>()) malformed(label + " must be an object");
    return &value.get<picojson::object>();
}

[[nodiscard]] const picojson::array* array_value(
    const picojson::value& value, std::string label) {
    if (!value.is<picojson::array>()) malformed(label + " must be an array");
    return &value.get<picojson::array>();
}

[[nodiscard]] std::string string_value(
    const picojson::value& value, const std::string& label) {
    if (!value.is<std::string>() || value.get<std::string>().empty()) {
        malformed(label + " must be a non-empty string");
    }
    return value.get<std::string>();
}

[[nodiscard]] float float_value(
    const picojson::value& value, const std::string& label) {
    if (!value.is<double>() || !std::isfinite(value.get<double>()) ||
        std::abs(value.get<double>()) > std::numeric_limits<float>::max()) {
        malformed(label + " must be a finite float");
    }
    return static_cast<float>(value.get<double>());
}

[[nodiscard]] int integer_value(
    const picojson::value& value, const std::string& label) {
    const float number = float_value(value, label);
    if (number != std::trunc(number) || number < 1.0F ||
        number > static_cast<float>(std::numeric_limits<int>::max())) {
        malformed(label + " must be a positive integer");
    }
    return static_cast<int>(number);
}

[[nodiscard]] int nonnegative_integer_value(
    const picojson::value& value, const std::string& label) {
    const float number = float_value(value, label);
    if (number != std::trunc(number) || number < 0.0F ||
        number > static_cast<float>(std::numeric_limits<int>::max())) {
        malformed(label + " must be a non-negative integer");
    }
    return static_cast<int>(number);
}

template <std::size_t Size>
[[nodiscard]] std::array<float, Size> float_array(
    const picojson::value& value, const std::string& label) {
    const auto& array = *array_value(value, label);
    if (array.size() != Size) {
        malformed(label + " must contain exactly " + std::to_string(Size) + " numbers");
    }
    std::array<float, Size> result{};
    for (std::size_t index = 0; index < Size; ++index) {
        result[index] = float_value(array[index], label + "[" + std::to_string(index) + "]");
    }
    return result;
}

[[nodiscard]] ObstacleType obstacle_type(
    const picojson::value& value, const std::string& label) {
    const std::string type = string_value(value, label);
    if (type == "sphere") return ObstacleType::sphere;
    if (type == "cylinder") return ObstacleType::cylinder;
    if (type == "box") return ObstacleType::box;
    malformed(label + " must be sphere, cylinder, or box");
}

[[nodiscard]] Obstacle parse_placement(
    const picojson::value& value, const EnvironmentPack& pack,
    std::size_t index, std::set<std::string>& ids) {
    const std::string label = "obstacle_placements[" + std::to_string(index) + "]";
    const auto& object = *object_value(value, label);
    Obstacle result;
    result.stable_id = string_value(member(object, "id", label), label + ".id");
    if (!ids.insert(result.stable_id).second) malformed(label + ".id must be unique");
    result.subtype = string_value(member(object, "subtype", label), label + ".subtype");
    const auto subtype = pack.obstacles.subtypes.find(result.subtype);
    if (subtype == pack.obstacles.subtypes.end()) {
        malformed(label + ".subtype names an undeclared obstacle subtype");
    }
    result.variant = nonnegative_integer_value(
        member(object, "variant", label), label + ".variant");
    if (result.variant < 0 || result.variant >= subtype->second.variants) {
        malformed(label + ".variant is outside the subtype variant range");
    }
    result.type = obstacle_type(member(object, "type", label), label + ".type");
    const auto position = float_array<3>(member(object, "pos", label), label + ".pos");
    result.center = {position[0], position[1], position[2]};
    if (result.type == ObstacleType::box) {
        const auto extents = float_array<3>(
            member(object, "half_extents", label), label + ".half_extents");
        if (std::ranges::any_of(extents, [](float value_) { return value_ <= 0.0F; })) {
            malformed(label + ".half_extents must be positive");
        }
        result.extents = {extents[0], extents[1], extents[2]};
    } else {
        result.radius = float_value(member(object, "radius", label), label + ".radius");
        if (result.radius <= 0.0F) malformed(label + ".radius must be positive");
        if (result.type == ObstacleType::cylinder) {
            const float height = float_value(member(object, "height", label), label + ".height");
            if (height <= 0.0F) malformed(label + ".height must be positive");
            result.half_height = height * 0.5F;
        }
    }
    return result;
}

void require_file(const EnvironmentPack& pack, std::string_view path, const char* label) {
    const auto resolved = resolve_environment_asset(pack, path);
    if (!std::filesystem::is_regular_file(resolved)) {
        throw std::runtime_error(
            std::string("environment pack ") + label + " not found: " + resolved.string());
    }
}

}  // namespace

EnvironmentPack parse_environment_pack(
    std::string_view json, const std::filesystem::path& directory, std::string id) {
    const picojson::value root = parse_json(json);
    const auto& object = root.get<picojson::object>();
    EnvironmentPack result;
    result.directory = directory;
    result.id = id.empty() ? directory.filename().string() : std::move(id);
    if (result.id.empty()) malformed("id must not be empty");
    result.name = string_value(member(object, "name", "root"), "name");
    result.version = integer_value(member(object, "version", "root"), "version");

    result.terrain = parse_terrain_manifest(
        member(object, "terrain", "root").serialize());

    const auto& sky = *object_value(member(object, "sky", "root"), "sky");
    result.sky.hdr = string_value(member(sky, "hdr", "sky"), "sky.hdr");
    if (const auto* exposure = optional_member(sky, "exposure")) {
        result.sky.exposure = float_value(*exposure, "sky.exposure");
        if (result.sky.exposure <= 0.0F) malformed("sky.exposure must be positive");
    }
    if (const auto* azimuth = optional_member(sky, "sunAzimuth")) {
        result.sky.sun_azimuth_deg = float_value(*azimuth, "sky.sunAzimuth");
    }
    if (const auto* elevation = optional_member(sky, "sunElevation")) {
        result.sky.sun_elevation_deg = float_value(*elevation, "sky.sunElevation");
    }

    const auto& lighting = *object_value(
        member(object, "lighting", "root"), "lighting");
    result.lighting.sun_color = float_array<3>(
        member(lighting, "sunColor", "lighting"), "lighting.sunColor");
    result.lighting.sun_intensity = float_value(
        member(lighting, "sunIntensity", "lighting"), "lighting.sunIntensity");
    result.lighting.ambient_color = float_array<3>(
        member(lighting, "ambientColor", "lighting"), "lighting.ambientColor");
    result.lighting.ambient_intensity = float_value(
        member(lighting, "ambientIntensity", "lighting"), "lighting.ambientIntensity");
    result.lighting.fog_density = float_value(
        member(lighting, "fogDensity", "lighting"), "lighting.fogDensity");
    result.lighting.fog_color = float_array<3>(
        member(lighting, "fogColor", "lighting"), "lighting.fogColor");
    if (result.lighting.sun_intensity < 0.0F ||
        result.lighting.ambient_intensity < 0.0F ||
        result.lighting.fog_density < 0.0F) {
        malformed("lighting intensities and fogDensity must be non-negative");
    }

    result.obstacles = parse_obstacle_manifest(
        member(object, "obstacles", "root").serialize());

    const auto& spawn = *object_value(member(object, "spawn", "root"), "spawn");
    result.spawn.minimum = float_array<2>(member(spawn, "min", "spawn"), "spawn.min");
    result.spawn.maximum = float_array<2>(member(spawn, "max", "spawn"), "spawn.max");
    result.spawn.default_altitude = float_value(
        member(spawn, "defaultAltitude", "spawn"), "spawn.defaultAltitude");
    if (result.spawn.minimum[0] >= result.spawn.maximum[0] ||
        result.spawn.minimum[1] >= result.spawn.maximum[1] ||
        result.spawn.default_altitude <= 0.0F) {
        malformed("spawn bounds must increase and defaultAltitude must be positive");
    }

    const auto& placements = *array_value(
        member(object, "obstacle_placements", "root"), "obstacle_placements");
    result.obstacle_placements.reserve(placements.size());
    std::set<std::string> ids;
    for (std::size_t index = 0; index < placements.size(); ++index) {
        result.obstacle_placements.push_back(parse_placement(
            placements[index], result, index, ids));
    }
    normalize_obstacles(result.obstacle_placements);
    return result;
}

EnvironmentPack load_environment_pack(const std::filesystem::path& directory) {
    EnvironmentPack pack = parse_environment_pack(
        read_text_file(directory / "pack.json"), directory);
    require_file(pack, pack.terrain.heightmap, "terrain.heightmap");
    require_file(pack, pack.terrain.albedo, "terrain.albedo");
    require_file(pack, pack.sky.hdr, "sky.hdr");
    for (const auto& [name, subtype] : pack.obstacles.subtypes) {
        for (int variant = 0; variant < subtype.variants; ++variant) {
            const std::string stem = subtype.variants == 1
                ? subtype.folder : subtype.folder + "/variant-" + std::to_string(variant);
            const auto declared = resolve_environment_asset(
                pack, stem + "." + subtype.extension);
            const auto gltf = resolve_environment_asset(pack, stem + ".gltf");
            const auto glb = resolve_environment_asset(pack, stem + ".glb");
            if (!std::filesystem::is_regular_file(declared) &&
                !std::filesystem::is_regular_file(gltf) &&
                !std::filesystem::is_regular_file(glb)) {
                throw std::runtime_error(
                    "environment pack obstacle asset not found for " + name +
                    " variant " + std::to_string(variant));
            }
        }
    }
    return pack;
}

std::vector<std::filesystem::path> discover_environment_packs(
    const std::filesystem::path& environments_directory) {
    std::vector<std::filesystem::path> result;
    std::error_code error;
    for (std::filesystem::directory_iterator iterator(environments_directory, error), end;
         !error && iterator != end; iterator.increment(error)) {
        if (iterator->is_directory() &&
            std::filesystem::is_regular_file(iterator->path() / "pack.json")) {
            result.push_back(iterator->path());
        }
    }
    if (error) {
        throw std::runtime_error(
            "could not discover environment packs: " + error.message());
    }
    std::ranges::sort(result, {}, [](const auto& path) {
        return path.filename().string();
    });
    return result;
}

std::filesystem::path resolve_environment_asset(
    const EnvironmentPack& pack, std::string_view relative_path) {
    const std::filesystem::path relative(relative_path);
    if (relative.empty() || relative.is_absolute()) {
        throw std::invalid_argument("environment asset path must be relative");
    }
    const auto candidate = (pack.directory / relative).lexically_normal();
    const auto root = pack.directory.parent_path().lexically_normal();
    auto mismatch = std::mismatch(root.begin(), root.end(), candidate.begin(), candidate.end());
    if (mismatch.first != root.end()) {
        throw std::invalid_argument(
            "environment asset path escapes environments directory: " +
            std::string(relative_path));
    }
    return candidate;
}

std::array<float, 3> environment_sun_direction(const SkyManifest& sky) noexcept {
    constexpr float radians_per_degree = 0.01745329251994329577F;
    const float azimuth = sky.sun_azimuth_deg * radians_per_degree;
    const float elevation = sky.sun_elevation_deg * radians_per_degree;
    const float horizontal = std::cos(elevation);
    return {
        horizontal * std::cos(azimuth),
        horizontal * std::sin(azimuth),
        std::sin(elevation),
    };
}

}  // namespace drone::render
