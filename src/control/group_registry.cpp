#include "control/group_registry.hpp"

#include <algorithm>

namespace drone {

bool GroupRegistry::valid_name(std::string_view name, GroupId except) const noexcept {
    if (name.empty()) return false;
    return std::none_of(groups_.begin(), groups_.end(), [&](const DroneGroup& group) {
        return group.id != except && group.name == name;
    });
}

std::optional<GroupId> GroupRegistry::create(
    std::string name, std::uint32_t color) {
    if (groups_.size() >= maximum_groups || !valid_name(name)) {
        return std::nullopt;
    }
    const GroupId id = next_id_++;
    groups_.push_back({id, std::move(name), color, {}});
    ++revision_;
    return id;
}

bool GroupRegistry::rename(GroupId id, std::string name) {
    DroneGroup* group = find(id);
    if (group == nullptr || !valid_name(name, id)) return false;
    group->name = std::move(name);
    ++revision_;
    return true;
}

bool GroupRegistry::erase(GroupId id) noexcept {
    const auto found = std::find_if(
        groups_.begin(), groups_.end(),
        [id](const DroneGroup& group) { return group.id == id; });
    if (found == groups_.end()) return false;
    groups_.erase(found);
    ++revision_;
    return true;
}

bool GroupRegistry::assign(
    GroupId id, std::span<const std::size_t> indices,
    std::size_t drone_count) {
    DroneGroup* group = find(id);
    if (group == nullptr) return false;
    const auto previous = group->indices;
    for (const std::size_t index : indices) {
        if (index < drone_count) group->indices.push_back(index);
    }
    std::sort(group->indices.begin(), group->indices.end());
    group->indices.erase(
        std::unique(group->indices.begin(), group->indices.end()),
        group->indices.end());
    if (group->indices != previous) ++revision_;
    return true;
}

bool GroupRegistry::unassign(
    GroupId id, std::span<const std::size_t> indices) noexcept {
    DroneGroup* group = find(id);
    if (group == nullptr) return false;
    const std::size_t previous_size = group->indices.size();
    for (const std::size_t index : indices) {
        const auto found = std::lower_bound(
            group->indices.begin(), group->indices.end(), index);
        if (found != group->indices.end() && *found == index) {
            group->indices.erase(found);
        }
    }
    if (group->indices.size() != previous_size) ++revision_;
    return true;
}

void GroupRegistry::trim(std::size_t drone_count) noexcept {
    bool changed = false;
    for (DroneGroup& group : groups_) {
        const auto invalid = std::lower_bound(
            group.indices.begin(), group.indices.end(), drone_count);
        changed = changed || invalid != group.indices.end();
        group.indices.erase(invalid, group.indices.end());
    }
    if (changed) ++revision_;
}

DroneGroup* GroupRegistry::find(GroupId id) noexcept {
    const auto found = std::find_if(
        groups_.begin(), groups_.end(),
        [id](const DroneGroup& group) { return group.id == id; });
    return found == groups_.end() ? nullptr : &*found;
}

const DroneGroup* GroupRegistry::find(GroupId id) const noexcept {
    const auto found = std::find_if(
        groups_.begin(), groups_.end(),
        [id](const DroneGroup& group) { return group.id == id; });
    return found == groups_.end() ? nullptr : &*found;
}

std::vector<GroupId> GroupRegistry::memberships(std::size_t index) const {
    std::vector<GroupId> result;
    result.reserve(groups_.size());
    for (const DroneGroup& group : groups_) {
        if (std::binary_search(group.indices.begin(), group.indices.end(), index)) {
            result.push_back(group.id);
        }
    }
    return result;
}

}  // namespace drone
