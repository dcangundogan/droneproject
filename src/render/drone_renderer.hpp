#pragma once

#include "render/drone_lod.hpp"
#include "render/environment/pack.hpp"
#include "render/visual_quality.hpp"
#include "core/backend.hpp"

#include <cstddef>
#include <filesystem>
#include <memory>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

namespace drone::render {

class Sky;
class SelectionState;

class DroneRenderer {
public:
    explicit DroneRenderer(const std::filesystem::path& asset_dir);
    ~DroneRenderer();
    DroneRenderer(const DroneRenderer&) = delete;
    DroneRenderer& operator=(const DroneRenderer&) = delete;

    void reset(std::size_t capacity);
#ifdef DRONE_HAS_CUDA
    void set_tactical_map_buffer(unsigned int buffer, std::size_t capacity);
#endif
    [[nodiscard]] PackedDroneCounts pack(
        const FrameView& frame, const glm::mat4& view_projection,
        glm::vec3 camera_position, bool realistic);
    void pack_selection(const FrameView& frame, const SelectionState& selection);
#ifdef DRONE_HAS_CUDA
    [[nodiscard]] PackedDroneCounts pack_device(
        DeviceSwarmView state, const glm::mat4& view_projection,
        glm::vec3 camera_position, bool realistic,
        bool update_tactical_map = false);
    void pack_selection_device(
        DeviceSwarmView state, const SelectionState& selection);
#endif

    void draw_shadow(bool enabled);
    void set_sun_direction(const SkyManifest& sky);
    void draw_opaque(const glm::mat4& view, const glm::mat4& projection,
                     const Sky& sky, float time_seconds, bool shadows_enabled,
                     const SkyManifest& sky_manifest,
                     const LightingManifest& lighting,
                     QualityPreset quality = QualityPreset::low);
    void draw_selection(const glm::mat4& view, const glm::mat4& projection,
                        int viewport_width, int viewport_height);

    [[nodiscard]] const PackedDroneCounts& counts() const noexcept;
    [[nodiscard]] unsigned int shadow_texture() const noexcept;
    [[nodiscard]] const glm::mat4& light_view_projection() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
