#pragma once

#include "render/gl/gpu_timer.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>

namespace drone::render {

class Camera;
class DroneRenderer;
class ObstacleRenderer;
class Profiler;
class ReplaySource;
class LiveSource;
class Sky;
class Terrain;
class Window;

class Renderer {
public:
    Renderer(Window& window, Profiler& profiler,
             const std::filesystem::path& asset_dir, bool realistic,
             bool shadows_enabled = true);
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

private:
    Window& window_;
    Profiler& profiler_;
    GpuTimer shadow_gpu_timer_;
    GpuTimer opaque_gpu_timer_;
    ReplaySource* source_ = nullptr;
    LiveSource* live_source_ = nullptr;
    std::unique_ptr<Sky> sky_;
    std::unique_ptr<Terrain> terrain_;
    std::unique_ptr<ObstacleRenderer> obstacles_;
    std::unique_ptr<DroneRenderer> drones_;
    bool realistic_ = true;
    bool shadows_enabled_ = true;
    float animation_time_seconds_ = 0.0F;
};

}  // namespace drone::render
