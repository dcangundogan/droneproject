#pragma once

#include "render/gl/shader.hpp"
#include "render/gl/gpu_timer.hpp"
#include "render/instances.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>

namespace drone::render {

class Camera;
class ObstacleRenderer;
class Profiler;
class ReplaySource;
class Sky;
class Terrain;
class Window;

class Renderer {
public:
    Renderer(Window& window, Profiler& profiler,
             const std::filesystem::path& asset_dir, bool realistic);
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    // Preallocates instance storage for the source outside the profiled frame
    // loop. A later source with more drones may still grow it in draw().
    void set_source(ReplaySource* source);
    void draw(Camera& camera, std::uint64_t frame_index, float delta_seconds);

private:
    Window& window_;
    Profiler& profiler_;
    GpuTimer opaque_gpu_timer_;
    ReplaySource* source_ = nullptr;
    std::unique_ptr<Sky> sky_;
    std::unique_ptr<Terrain> terrain_;
    std::unique_ptr<ObstacleRenderer> obstacles_;
    bool realistic_ = true;
    ShaderProgram program_;
    InstanceBuffer instances_;
    unsigned int vao_ = 0;
    unsigned int vertex_buffer_ = 0;
    unsigned int index_buffer_ = 0;
    int view_uniform_ = -1;
    int projection_uniform_ = -1;
};

}  // namespace drone::render
