#include "render/environment/editor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace drone::render {
namespace {

[[nodiscard]] bool same_obstacle(const Obstacle& a, const Obstacle& b) noexcept {
    return a.type == b.type && a.center.x == b.center.x &&
        a.center.y == b.center.y && a.center.z == b.center.z &&
        a.extents.x == b.extents.x && a.extents.y == b.extents.y &&
        a.extents.z == b.extents.z && a.radius == b.radius &&
        a.half_height == b.half_height && a.stable_id == b.stable_id &&
        a.subtype == b.subtype && a.variant == b.variant &&
        a.model_yaw_radians == b.model_yaw_radians &&
        a.model_scale == b.model_scale;
}

}  // namespace

EnvironmentEditor::EnvironmentEditor(EnvironmentPack pack, Apply apply)
    : pack_(std::move(pack)), apply_(std::move(apply)) {}

void EnvironmentEditor::reset(EnvironmentPack pack) {
    pack_ = std::move(pack);
    selected_id_.clear();
    undo_.clear();
    redo_.clear();
}

std::optional<std::size_t> EnvironmentEditor::selected_index() const noexcept {
    if (selected_id_.empty()) return std::nullopt;
    const auto found = std::ranges::find(
        pack_.obstacle_placements, selected_id_, &Obstacle::stable_id);
    if (found == pack_.obstacle_placements.end()) return std::nullopt;
    return static_cast<std::size_t>(
        std::distance(pack_.obstacle_placements.begin(), found));
}

const Obstacle* EnvironmentEditor::selected() const noexcept {
    const auto index = selected_index();
    return index.has_value() ? &pack_.obstacle_placements[*index] : nullptr;
}

void EnvironmentEditor::select(std::optional<std::size_t> index) noexcept {
    selected_id_ = index.has_value() && *index < pack_.obstacle_placements.size()
        ? pack_.obstacle_placements[*index].stable_id : std::string{};
}

std::size_t EnvironmentEditor::add(
    std::string subtype, int variant, ObstacleType type, Vec3 surface) {
    const auto declared = pack_.obstacles.subtypes.find(subtype);
    if (declared == pack_.obstacles.subtypes.end() || variant < 0 ||
        variant >= declared->second.variants) {
        throw std::invalid_argument("editor palette selection is not declared by the pack");
    }
    remember();
    Obstacle obstacle;
    obstacle.type = type;
    obstacle.center = surface;
    obstacle.stable_id = next_id();
    obstacle.subtype = std::move(subtype);
    obstacle.variant = variant;
    if (type == ObstacleType::box) {
        obstacle.extents = {2.5F, 2.5F, 2.5F};
        obstacle.center.z += obstacle.extents.z;
    } else {
        obstacle.radius = 2.5F;
        if (type == ObstacleType::cylinder) {
            obstacle.half_height = 6.0F;
            obstacle.center.z += obstacle.half_height;
        } else {
            obstacle.center.z += obstacle.radius;
        }
    }
    pack_.obstacle_placements.push_back(std::move(obstacle));
    selected_id_ = pack_.obstacle_placements.back().stable_id;
    publish(EditorChange::obstacles);
    return pack_.obstacle_placements.size() - 1;
}

bool EnvironmentEditor::update_selected(Obstacle obstacle) {
    const auto index = selected_index();
    if (!index.has_value()) return false;
    obstacle.stable_id = selected_id_;
    obstacle.model_scale = std::max(obstacle.model_scale, 0.01F);
    obstacle.radius = std::max(obstacle.radius, 0.01F);
    obstacle.half_height = std::max(obstacle.half_height, 0.01F);
    obstacle.extents.x = std::max(obstacle.extents.x, 0.01F);
    obstacle.extents.y = std::max(obstacle.extents.y, 0.01F);
    obstacle.extents.z = std::max(obstacle.extents.z, 0.01F);
    if (same_obstacle(pack_.obstacle_placements[*index], obstacle)) return false;
    remember();
    pack_.obstacle_placements[*index] = std::move(obstacle);
    publish(EditorChange::obstacles);
    return true;
}

bool EnvironmentEditor::erase_selected() {
    const auto index = selected_index();
    if (!index.has_value()) return false;
    remember();
    pack_.obstacle_placements.erase(pack_.obstacle_placements.begin() +
        static_cast<std::ptrdiff_t>(*index));
    selected_id_.clear();
    publish(EditorChange::obstacles);
    return true;
}

bool EnvironmentEditor::set_terrain(
    float world_size, float max_height, int segments) {
    world_size = std::max(world_size, 1.0F);
    max_height = std::max(max_height, 0.0F);
    segments = std::clamp(segments, 1, 1024);
    if (pack_.terrain.world_size == world_size &&
        pack_.terrain.max_height == max_height &&
        pack_.terrain.segments == segments) return false;
    remember();
    pack_.terrain.world_size = world_size;
    pack_.terrain.max_height = max_height;
    pack_.terrain.segments = segments;
    publish(EditorChange::terrain);
    return true;
}

bool EnvironmentEditor::undo() {
    if (undo_.empty()) return false;
    Snapshot previous = std::move(undo_.back());
    undo_.pop_back();
    redo_.push_back(snapshot());
    restore(std::move(previous), EditorChange::all);
    return true;
}

bool EnvironmentEditor::redo() {
    if (redo_.empty()) return false;
    Snapshot next = std::move(redo_.back());
    redo_.pop_back();
    undo_.push_back(snapshot());
    restore(std::move(next), EditorChange::all);
    return true;
}

void EnvironmentEditor::save() const { save_environment_pack(pack_); }

EnvironmentPack EnvironmentEditor::save_as(
    std::string_view id, std::string name) const {
    if (id.empty() || !std::ranges::all_of(id, [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-';
        })) {
        throw std::invalid_argument("pack id must use lowercase letters, digits, and hyphens");
    }
    if (name.empty()) throw std::invalid_argument("pack name must not be empty");
    return save_environment_pack_as(
        pack_, pack_.directory.parent_path() / std::string(id), std::move(name));
}

EnvironmentEditor::Snapshot EnvironmentEditor::snapshot() const {
    return {pack_, selected_id_};
}

void EnvironmentEditor::restore(Snapshot snapshot_, EditorChange change) {
    pack_ = std::move(snapshot_.pack);
    selected_id_ = std::move(snapshot_.selected_id);
    publish(change);
}

void EnvironmentEditor::remember() {
    undo_.push_back(snapshot());
    if (undo_.size() > history_limit) undo_.pop_front();
    redo_.clear();
}

void EnvironmentEditor::publish(EditorChange change) {
    if (change == EditorChange::obstacles || change == EditorChange::all) {
        normalize_obstacles(pack_.obstacle_placements);
    }
    if (apply_) apply_(pack_, change);
}

std::string EnvironmentEditor::next_id() const {
    for (std::size_t suffix = 1;; ++suffix) {
        const std::string candidate = "editor-" + std::to_string(suffix);
        if (std::ranges::none_of(pack_.obstacle_placements,
                [&](const Obstacle& obstacle) {
                    return obstacle.stable_id == candidate;
                })) return candidate;
    }
}

}  // namespace drone::render
