#include "support/golden_trace.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>

#include <picojson.h>

namespace drone::test {
namespace {

const picojson::value& member(const picojson::object& object, const char* key) {
    const auto found = object.find(key);
    if (found == object.end()) {
        throw std::runtime_error(std::string("golden trace manifest is missing key: ") + key);
    }
    return found->second;
}

std::size_t size_value(const picojson::value& value, const std::string& label) {
    if (!value.is<double>()) {
        throw std::runtime_error(label + " must be a number");
    }
    const double number = value.get<double>();
    if (number < 0.0 || number > static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
        number != static_cast<double>(static_cast<std::size_t>(number))) {
        throw std::runtime_error(label + " must be a non-negative integer");
    }
    return static_cast<std::size_t>(number);
}

std::string string_value(const picojson::value& value, const std::string& label) {
    if (!value.is<std::string>()) {
        throw std::runtime_error(label + " must be a string");
    }
    return value.get<std::string>();
}

}  // namespace

GoldenTrace GoldenTrace::load(const std::filesystem::path& manifest_path) {
    if constexpr (std::endian::native != std::endian::little) {
        throw std::runtime_error("little-endian golden traces are not supported on this host");
    }

    std::ifstream manifest_stream(manifest_path);
    if (!manifest_stream) {
        throw std::runtime_error("cannot open golden trace manifest: " + manifest_path.string());
    }

    picojson::value root_value;
    const std::string parse_error = picojson::parse(root_value, manifest_stream);
    if (!parse_error.empty()) {
        throw std::runtime_error("invalid golden trace manifest: " + parse_error);
    }
    if (!root_value.is<picojson::object>()) {
        throw std::runtime_error("golden trace manifest root must be an object");
    }
    const auto& root = root_value.get<picojson::object>();
    if (string_value(member(root, "format"), "format") != "paralleldrone-golden-trace") {
        throw std::runtime_error("unsupported golden trace format");
    }
    if (size_value(member(root, "version"), "version") != 1U) {
        throw std::runtime_error("unsupported golden trace version");
    }
    if (string_value(member(root, "dtype"), "dtype") != "<f4") {
        throw std::runtime_error("golden trace dtype must be little-endian float32");
    }

    const auto& shape_value = member(root, "shape");
    if (!shape_value.is<picojson::array>() || shape_value.get<picojson::array>().size() != 3U) {
        throw std::runtime_error("shape must contain [ticks, drones, stride]");
    }
    const auto& shape = shape_value.get<picojson::array>();

    GoldenTrace result;
    result.tick_count_ = size_value(shape[0], "shape[0]");
    result.drone_count_ = size_value(shape[1], "shape[1]");
    result.stride_ = size_value(shape[2], "shape[2]");
    result.scenario_ = string_value(member(root, "scenario"), "scenario");
    result.seed_ = static_cast<int>(size_value(member(root, "seed"), "seed"));
    result.control_dt_ = static_cast<float>(member(root, "control_dt").get<double>());
    result.physics_dt_ = static_cast<float>(member(root, "physics_dt").get<double>());

    const auto& fields_value = member(root, "fields");
    if (!fields_value.is<picojson::array>()) {
        throw std::runtime_error("fields must be an array");
    }
    std::size_t next_offset = 0;
    for (const auto& field_value : fields_value.get<picojson::array>()) {
        if (!field_value.is<picojson::object>()) {
            throw std::runtime_error("each field must be an object");
        }
        const auto& field_object = field_value.get<picojson::object>();
        TraceField field{
            string_value(member(field_object, "name"), "field.name"),
            size_value(member(field_object, "components"), "field.components"),
            size_value(member(field_object, "offset"), "field.offset"),
        };
        if (field.components == 0U || field.offset != next_offset) {
            throw std::runtime_error("field offsets must be contiguous and non-empty");
        }
        next_offset += field.components;
        result.fields_.push_back(std::move(field));
    }
    if (next_offset != result.stride_) {
        throw std::runtime_error("field widths do not match trace stride");
    }

    if (result.tick_count_ != 0U && result.drone_count_ >
            std::numeric_limits<std::size_t>::max() / result.tick_count_) {
        throw std::runtime_error("golden trace dimensions overflow");
    }
    const std::size_t rows = result.tick_count_ * result.drone_count_;
    if (result.stride_ != 0U && rows > std::numeric_limits<std::size_t>::max() / result.stride_) {
        throw std::runtime_error("golden trace dimensions overflow");
    }
    const std::size_t sample_count = rows * result.stride_;
    result.samples_.resize(sample_count);

    const auto binary_name = string_value(member(root, "binary_file"), "binary_file");
    const auto binary_path = manifest_path.parent_path() / binary_name;
    std::ifstream binary_stream(binary_path, std::ios::binary | std::ios::ate);
    if (!binary_stream) {
        throw std::runtime_error("cannot open golden trace binary: " + binary_path.string());
    }
    const auto file_size = binary_stream.tellg();
    const auto expected_size = static_cast<std::streamoff>(sample_count * sizeof(float));
    if (file_size != expected_size) {
        throw std::runtime_error("golden trace binary byte count does not match manifest");
    }
    binary_stream.seekg(0);
    binary_stream.read(
        reinterpret_cast<char*>(result.samples_.data()),
        static_cast<std::streamsize>(expected_size)
    );
    if (!binary_stream) {
        throw std::runtime_error("failed while reading golden trace binary");
    }
    return result;
}

std::span<const float> GoldenTrace::drone(std::size_t tick, std::size_t index) const {
    if (tick >= tick_count_ || index >= drone_count_) {
        throw std::out_of_range("golden trace sample index is out of range");
    }
    const std::size_t offset = (tick * drone_count_ + index) * stride_;
    return std::span<const float>(samples_.data() + offset, stride_);
}

}  // namespace drone::test
