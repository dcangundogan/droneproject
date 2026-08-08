#pragma once

#include "render/environment/pack.hpp"

#include <cstddef>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

namespace drone::render {

enum class EditorChange { obstacles, terrain, all };

// GL-free environment editor state. Snapshot history is intentionally bounded:
// packs are small, and full snapshots make compound gizmo/hitbox edits atomic.
class EnvironmentEditor {
public:
    using Apply = std::function<void(const EnvironmentPack&, EditorChange)>;

    explicit EnvironmentEditor(EnvironmentPack pack, Apply apply = {});

    void reset(EnvironmentPack pack);
    [[nodiscard]] const EnvironmentPack& pack() const noexcept { return pack_; }
    [[nodiscard]] std::optional<std::size_t> selected_index() const noexcept;
    [[nodiscard]] const Obstacle* selected() const noexcept;
    void select(std::optional<std::size_t> index) noexcept;

    [[nodiscard]] std::size_t add(
        std::string subtype, int variant, ObstacleType type, Vec3 surface);
    bool update_selected(Obstacle obstacle);
    bool erase_selected();
    bool set_terrain(float world_size, float max_height, int segments);

    [[nodiscard]] bool can_undo() const noexcept { return !undo_.empty(); }
    [[nodiscard]] bool can_redo() const noexcept { return !redo_.empty(); }
    bool undo();
    bool redo();
    void save() const;
    [[nodiscard]] EnvironmentPack save_as(
        std::string_view id, std::string name) const;

private:
    struct Snapshot {
        EnvironmentPack pack;
        std::string selected_id;
    };

    [[nodiscard]] Snapshot snapshot() const;
    void restore(Snapshot snapshot, EditorChange change);
    void remember();
    void publish(EditorChange change);
    [[nodiscard]] std::string next_id() const;

    static constexpr std::size_t history_limit = 50;
    EnvironmentPack pack_;
    Apply apply_;
    std::string selected_id_;
    std::deque<Snapshot> undo_;
    std::deque<Snapshot> redo_;
};

}  // namespace drone::render
