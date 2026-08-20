#pragma once

#include "render/environment/pack.hpp"
#include "render/gl/gpu_timer.hpp"
#include "render/visual_quality.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace drone::render {

class Camera;
class DroneRenderer;
class EnvironmentLoader;
class EnvironmentEditor;
enum class EditorChange;
class ObstacleRenderer;
class Profiler;
class ReplaySource;
class LiveSource;
class Sky;
class Terrain;
class Window;
class MultisampleTarget;
class SelectionState;
class TacticalMapRenderer;

class Renderer {
public:
    Renderer(Window& window, Profiler& profiler, SelectionState& selection,
             const std::filesystem::path& asset_dir, bool realistic,
             bool shadows_enabled = true,
             std::string_view initial_environment = "default",
             int msaa_samples = 0,
             QualityPreset quality = QualityPreset::low);
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    // Preallocates instance storage for the source outside the profiled frame
    // loop. A later source with more drones may still grow it in draw().
    void set_source(ReplaySource* source);
    void set_live_source(LiveSource* source);
    void draw(Camera& camera, std::uint64_t frame_index, float delta_seconds);
    [[nodiscard]] bool realistic() const noexcept { return realistic_; }
    void set_realistic(bool value) noexcept { realistic_ = value; }
    [[nodiscard]] bool shadows_enabled() const noexcept { return shadows_enabled_; }
    void set_shadows_enabled(bool value) noexcept { shadows_enabled_ = value; }
    [[nodiscard]] int msaa_samples() const noexcept;
    [[nodiscard]] int maximum_msaa_samples() const noexcept;
    void set_msaa_samples(int samples);
    [[nodiscard]] QualityPreset quality() const noexcept { return quality_; }
    void set_quality(QualityPreset quality);
    [[nodiscard]] std::size_t environment_count() const noexcept;
    [[nodiscard]] std::string_view environment_name(std::size_t index) const noexcept;
    [[nodiscard]] std::string_view environment_id(std::size_t index) const noexcept;
    [[nodiscard]] std::size_t active_environment_index() const noexcept {
        return active_environment_index_;
    }
    [[nodiscard]] bool request_environment(std::size_t index);
    [[nodiscard]] bool request_environment(std::string_view id);
    [[nodiscard]] bool environment_loading() const noexcept;
    [[nodiscard]] const std::string& environment_error() const noexcept {
        return environment_error_;
    }
    [[nodiscard]] double last_environment_swap_ms() const noexcept {
        return last_environment_swap_ms_;
    }
    [[nodiscard]] std::uint64_t obstacle_generation() const noexcept {
        return obstacle_generation_;
    }
    [[nodiscard]] std::uint64_t last_environment_swap_frame() const noexcept {
        return last_environment_swap_frame_;
    }
    [[nodiscard]] EnvironmentEditor& editor() noexcept;
    [[nodiscard]] const EnvironmentEditor& editor() const noexcept;
    [[nodiscard]] std::optional<std::size_t> pick_obstacle(
        const Camera& camera, int x, int y);
    [[nodiscard]] float terrain_height_at(float x, float y) const noexcept;
    [[nodiscard]] float terrain_world_size() const noexcept {
        return environment_.terrain.world_size;
    }
    [[nodiscard]] TacticalMapRenderer& tactical_map() noexcept;
    [[nodiscard]] bool hitboxes_visible() const noexcept {
        return hitboxes_visible_;
    }
    void set_hitboxes_visible(bool visible) noexcept {
        hitboxes_visible_ = visible;
    }
    bool save_environment();
    bool save_environment_as(std::string_view id, std::string name);
    [[nodiscard]] const std::string& editor_message() const noexcept {
        return editor_message_;
    }

private:
    struct EnvironmentChoice {
        std::filesystem::path directory;
        std::string id;
        std::string name;
    };

    void poll_environment(std::uint64_t frame_index);
    void install_environment(EnvironmentPack pack);
    void apply_editor_pack(const EnvironmentPack& pack, EditorChange change);

    Window& window_;
    Profiler& profiler_;
    SelectionState& selection_;
    GpuTimer shadow_gpu_timer_;
    GpuTimer opaque_gpu_timer_;
    ReplaySource* source_ = nullptr;
    LiveSource* live_source_ = nullptr;
    std::vector<EnvironmentChoice> environment_choices_;
    EnvironmentPack environment_;
    std::unique_ptr<EnvironmentLoader> environment_loader_;
    std::unique_ptr<EnvironmentEditor> editor_;
    std::optional<std::size_t> pending_environment_index_;
    std::size_t active_environment_index_ = 0;
    std::string environment_error_;
    double last_environment_swap_ms_ = 0.0;
    std::uint64_t obstacle_generation_ = 0;
    std::uint64_t last_environment_swap_frame_ = 0;
    std::unique_ptr<Sky> sky_;
    std::unique_ptr<Terrain> terrain_;
    std::unique_ptr<ObstacleRenderer> obstacles_;
    // Declared before DroneRenderer so CUDA unregisters the shared map buffer
    // before the tactical map destroys it.
    std::unique_ptr<TacticalMapRenderer> tactical_map_;
    std::unique_ptr<DroneRenderer> drones_;
    std::unique_ptr<MultisampleTarget> multisample_target_;
    bool realistic_ = true;
    bool shadows_enabled_ = true;
    QualityPreset quality_ = QualityPreset::low;
    bool hitboxes_visible_ = false;
    std::string editor_message_;
    float animation_time_seconds_ = 0.0F;
};

}  // namespace drone::render
