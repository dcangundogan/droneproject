#include "control/command_recording.hpp"

#include <picojson.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace drone {
namespace {

const char* type_token(CommandType type) noexcept {
    switch (type) {
    case CommandType::takeoff: return "takeoff";
    case CommandType::land: return "land";
    case CommandType::hold: return "hold";
    case CommandType::move_to: return "move_to";
    case CommandType::set_altitude: return "set_altitude";
    case CommandType::set_speed: return "set_speed";
    case CommandType::formation_grid: return "formation_grid";
    case CommandType::formation_circle: return "formation_circle";
    case CommandType::formation_v: return "formation_v";
    case CommandType::formation_column: return "formation_column";
    case CommandType::formation_arrow: return "formation_arrow";
    case CommandType::formation_helix: return "formation_helix";
    case CommandType::formation_rings: return "formation_rings";
    case CommandType::return_home: return "return_home";
    }
    return "hold";
}

bool parse_type(std::string_view token, CommandType& type) noexcept {
    constexpr std::array<std::pair<std::string_view, CommandType>, 14> values{{
        {"takeoff", CommandType::takeoff}, {"land", CommandType::land},
        {"hold", CommandType::hold}, {"move_to", CommandType::move_to},
        {"set_altitude", CommandType::set_altitude},
        {"set_speed", CommandType::set_speed},
        {"formation_grid", CommandType::formation_grid},
        {"formation_circle", CommandType::formation_circle},
        {"formation_v", CommandType::formation_v},
        {"formation_column", CommandType::formation_column},
        {"formation_arrow", CommandType::formation_arrow},
        {"formation_helix", CommandType::formation_helix},
        {"formation_rings", CommandType::formation_rings},
        {"return_home", CommandType::return_home},
    }};
    for (const auto& value : values) {
        if (value.first == token) {
            type = value.second;
            return true;
        }
    }
    return false;
}

[[nodiscard]] std::string_view priority_token(CommandPriority priority) noexcept {
    return priority == CommandPriority::immediate ? "immediate" : "normal";
}

[[nodiscard]] CommandPriority parse_priority(std::string_view token) noexcept {
    return token == "immediate" ? CommandPriority::immediate
                                : CommandPriority::normal;
}

std::vector<std::size_t> resolved_selection(
    const CommandRequest& request, std::span<const std::size_t> selection,
    const GroupRegistry& groups, std::size_t drone_count) {
    std::vector<std::size_t> result;
    if (request.target.kind == CommandTargetKind::selection) {
        result.assign(selection.begin(), selection.end());
    } else if (request.target.kind == CommandTargetKind::group) {
        const DroneGroup* group = groups.find(request.target.group_id);
        if (group != nullptr) result = group->indices;
    }
    result.erase(std::remove_if(result.begin(), result.end(),
        [drone_count](std::size_t index) { return index >= drone_count; }),
        result.end());
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

const picojson::value* member(
    const picojson::object& object, const char* name) noexcept {
    const auto found = object.find(name);
    return found == object.end() ? nullptr : &found->second;
}

bool number_member(const picojson::object& object, const char* name,
                   double& value) noexcept {
    const picojson::value* item = member(object, name);
    if (item == nullptr || !item->is<double>()) return false;
    value = item->get<double>();
    return std::isfinite(value);
}

bool string_member(const picojson::object& object, const char* name,
                   std::string& value) {
    const picojson::value* item = member(object, name);
    if (item == nullptr || !item->is<std::string>()) return false;
    value = item->get<std::string>();
    return true;
}

RecordedCommand decode_line(std::string_view line, std::size_t line_number) {
    picojson::value root;
    const std::string text(line);
    const std::string error = picojson::parse(root, text);
    const auto fail = [line_number](const char* reason) -> RecordedCommand {
        throw std::runtime_error("invalid command sidecar line " +
            std::to_string(line_number) + ": " + reason);
    };
    if (!error.empty() || !root.is<picojson::object>()) return fail("invalid JSON");
    const auto& object = root.get<picojson::object>();
    double version = 0.0;
    double timestamp = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double value = 0.0;
    double drone = 0.0;
    std::string kind;
    std::string type;
    std::string target;
    std::string priority;
    if (!number_member(object, "v", version) || version != 1.0 ||
        !string_member(object, "kind", kind) || kind != "command" ||
        !number_member(object, "t", timestamp) || timestamp < 0.0 ||
        !string_member(object, "command", type) ||
        !string_member(object, "target", target) ||
        !number_member(object, "x", x) || !number_member(object, "y", y) ||
        !number_member(object, "z", z) || !number_member(object, "value", value) ||
        !number_member(object, "drone", drone)) {
        return fail("missing or invalid field");
    }
    constexpr double float_limit =
        static_cast<double>(std::numeric_limits<float>::max());
    if (std::abs(x) > float_limit || std::abs(y) > float_limit ||
        std::abs(z) > float_limit || std::abs(value) > float_limit) {
        return fail("command parameter is outside float range");
    }
    CommandType parsed_type;
    if (!parse_type(type, parsed_type)) return fail("unknown command");
    if (drone < 0.0 || std::floor(drone) != drone ||
        drone >= static_cast<double>(std::numeric_limits<std::size_t>::max())) {
        return fail("invalid drone index");
    }
    RecordedCommand result;
    result.timestamp = timestamp;
    result.request.type = parsed_type;
    // Recordings written before priority existed carry no such key.
    result.request.priority = string_member(object, "priority", priority)
        ? parse_priority(priority) : CommandPriority::normal;
    result.request.parameters = {
        static_cast<float>(x), static_cast<float>(y),
        static_cast<float>(z), static_cast<float>(value)};
    result.request.target.drone_index = static_cast<std::size_t>(drone);
    if (target == "all") {
        result.request.target.kind = CommandTargetKind::all;
    } else if (target == "single") {
        result.request.target.kind = CommandTargetKind::single;
    } else if (target == "selection") {
        result.request.target.kind = CommandTargetKind::selection;
        const picojson::value* indices = member(object, "indices");
        if (indices == nullptr || !indices->is<picojson::array>()) {
            return fail("selection has no indices");
        }
        for (const picojson::value& item : indices->get<picojson::array>()) {
            if (!item.is<double>()) return fail("invalid selection index");
            const double index = item.get<double>();
            if (!std::isfinite(index) || index < 0.0 || std::floor(index) != index ||
                index >= static_cast<double>(std::numeric_limits<std::size_t>::max())) {
                return fail("invalid selection index");
            }
            result.selection_snapshot.push_back(static_cast<std::size_t>(index));
        }
    } else {
        return fail("unknown target");
    }
    return result;
}

}  // namespace

CommandSidecarRecorder::CommandSidecarRecorder(const std::filesystem::path& path)
    : recorder_(path) {
    recorder_.start();
}

CommandSidecarRecorder::~CommandSidecarRecorder() = default;

void CommandSidecarRecorder::record(
    const CommandRequest& request, std::span<const std::size_t> current_selection,
    const GroupRegistry& groups, std::size_t drone_count,
    double simulation_time) noexcept {
    try {
        const bool snapshot_target =
            request.target.kind == CommandTargetKind::selection ||
            request.target.kind == CommandTargetKind::group;
        const std::vector<std::size_t> indices = resolved_selection(
            request, current_selection, groups, drone_count);
        std::ostringstream line;
        line << std::setprecision(std::numeric_limits<double>::max_digits10)
             << "{\"v\":1,\"kind\":\"command\",\"t\":" << simulation_time
             << ",\"command\":\"" << type_token(request.type)
             << "\",\"priority\":\"" << priority_token(request.priority)
             << "\",\"target\":\""
             << (snapshot_target ? "selection" :
                 (request.target.kind == CommandTargetKind::single ? "single" : "all"))
             << "\",\"drone\":" << request.target.drone_index
             << ",\"x\":" << request.parameters.x
             << ",\"y\":" << request.parameters.y
             << ",\"z\":" << request.parameters.z
             << ",\"value\":" << request.parameters.value
             << ",\"indices\":[";
        for (std::size_t index = 0; index < indices.size(); ++index) {
            if (index != 0U) line << ',';
            line << indices[index];
        }
        line << "]}";
        recorder_.on_line(line.str());
    } catch (...) {
        // FrameRecorder follows the same non-blocking failure policy. A write
        // failure must never prevent an already accepted flight command.
    }
}

void CommandSidecarRecorder::stop() { recorder_.stop(); }

std::size_t CommandSidecarRecorder::dropped() const noexcept {
    return recorder_.dropped();
}

std::vector<RecordedCommand> load_command_sidecar(
    const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("could not open command sidecar: " + path.string());
    }
    std::vector<RecordedCommand> commands;
    std::string line;
    std::size_t line_number = 0;
    double previous_timestamp = 0.0;
    while (std::getline(input, line)) {
        ++line_number;
        if (line.empty()) continue;
        RecordedCommand command = decode_line(line, line_number);
        if (!commands.empty() && command.timestamp < previous_timestamp) {
            throw std::runtime_error("command sidecar timestamps are not monotonic");
        }
        previous_timestamp = command.timestamp;
        commands.push_back(std::move(command));
    }
    return commands;
}

CommandSidecarPlayback::CommandSidecarPlayback(
    std::vector<RecordedCommand> commands)
    : commands_(std::move(commands)) {
}

void CommandSidecarPlayback::tick(
    CommandCenter& center, std::size_t drone_count, double simulation_time) {
    while (next_ < commands_.size() &&
           commands_[next_].timestamp <= simulation_time + 1.0e-9) {
        const RecordedCommand& command = commands_[next_];
        if (!center.issue(command.request, command.selection_snapshot,
                          drone_count, simulation_time).has_value()) {
            return;
        }
        ++next_;
    }
}

}  // namespace drone
