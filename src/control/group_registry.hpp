#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace drone {

using GroupId = std::uint64_t;

// Why the last mutating call failed. The panel discarded every result, so an
// operator saw a button do nothing and could not tell an empty name from a
// duplicate one or from a full registry.
enum class GroupError {
    none, name_empty, name_taken, registry_full, not_found, selection_empty
};

struct DroneGroup {
    GroupId id = 0;
    std::string name;
    std::uint32_t color = 0xFF1AA6FFU;
    std::vector<std::size_t> indices;
};

class GroupRegistry {
public:
    static constexpr std::size_t maximum_groups = 64;

    [[nodiscard]] std::optional<GroupId> create(
        std::string name, std::uint32_t color = 0xFF1AA6FFU);
    [[nodiscard]] bool rename(GroupId id, std::string name);
    [[nodiscard]] bool erase(GroupId id) noexcept;
    [[nodiscard]] bool assign(
        GroupId id, std::span<const std::size_t> indices,
        std::size_t drone_count);
    [[nodiscard]] bool unassign(
        GroupId id, std::span<const std::size_t> indices) noexcept;
    void trim(std::size_t drone_count) noexcept;

    [[nodiscard]] DroneGroup* find(GroupId id) noexcept;
    [[nodiscard]] const DroneGroup* find(GroupId id) const noexcept;
    [[nodiscard]] const std::vector<DroneGroup>& groups() const noexcept {
        return groups_;
    }
    [[nodiscard]] std::uint64_t revision() const noexcept { return revision_; }
    [[nodiscard]] std::vector<GroupId> memberships(std::size_t index) const;
    // Reset by every mutating call, so it describes that call and no earlier
    // one. trim() is not an operator action and leaves it alone.
    [[nodiscard]] GroupError last_error() const noexcept { return last_error_; }

private:
    [[nodiscard]] bool valid_name(std::string_view name,
                                  GroupId except = 0) const noexcept;

    std::vector<DroneGroup> groups_;
    GroupId next_id_ = 1;
    std::uint64_t revision_ = 0;
    GroupError last_error_ = GroupError::none;
};

}  // namespace drone
