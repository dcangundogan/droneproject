#include "render/renderer.hpp"

#include "render/camera.hpp"
#include "render/drone_renderer.hpp"
#include "render/profiler.hpp"
#include "render/obstacle_renderer.hpp"
#include "render/replay/source.hpp"
#include "render/live/source.hpp"
#include "render/sky.hpp"
#include "render/terrain.hpp"
#include "render/window.hpp"
#include "render/assets/manifests.hpp"

#include <glad/gl.h>

#include <filesystem>

#include <glm/gtc/type_ptr.hpp>

namespace drone::render {

Renderer::Renderer(Window& window, Profiler& profiler,
                   const std::filesystem::path& asset_dir, bool realistic,
                   bool shadows_enabled)
    : window_(window), profiler_(profiler),
      shadow_gpu_timer_(profiler, Stage::shadow),
      opaque_gpu_timer_(profiler, Stage::opaque),
      sky_(std::make_unique<Sky>(asset_dir / "sky/sky.hdr")),
      terrain_([&]() {
          TerrainManifest manifest;
          try {
              manifest = parse_terrain_manifest(
                  read_text_file(asset_dir / "terrain/manifest.json"));
          } catch (const std::exception&) {
              manifest.heightmap.clear();
              manifest.albedo.clear();
          }
          return std::make_unique<Terrain>(asset_dir / "terrain", manifest);
      }()),
      obstacles_(std::make_unique<ObstacleRenderer>(asset_dir)),
      drones_(std::make_unique<DroneRenderer>(asset_dir)),
      realistic_(realistic), shadows_enabled_(shadows_enabled) {
    glEnable(GL_DEPTH_TEST);
}

Renderer::~Renderer() = default;

void Renderer::set_source(ReplaySource* source) {
    source_ = source;
    live_source_ = nullptr;
    if (source_ != nullptr) {
        drones_->reset(source_->current().count);
        obstacles_->set_obstacles(source_->obstacles());
    } else {
        obstacles_->set_obstacles({});
    }
}

void Renderer::set_live_source(LiveSource* source) {
    live_source_ = source;
    source_ = nullptr;
    if (live_source_ != nullptr) {
        obstacles_->set_obstacles(live_source_->obstacles());
        if (!live_source_->device_state().has_value()) {
            drones_->reset(live_source_->count());
        }
    } else {
        obstacles_->set_obstacles({});
    }
}

void Renderer::draw(Camera& camera, std::uint64_t frame_index,
                    float delta_seconds) {
    FrameView frame{};
    {
        ScopedCpuTimer timer(profiler_, Stage::replay);
        if (source_ != nullptr) frame = source_->current();
        else if (live_source_ != nullptr) frame = live_source_->current();
    }

    const int width = window_.width();
    const int height = window_.height();
    camera.set_viewport(width, height);
    camera.update(frame_index);
    const auto view = camera.view();
    const auto projection = camera.projection();
    animation_time_seconds_ += std::max(delta_seconds, 0.0F);
    {
        ScopedCpuTimer timer(profiler_, Stage::pack);
#ifdef DRONE_HAS_CUDA
        const auto device = live_source_ != nullptr
            ? live_source_->device_state() : std::nullopt;
        if (device.has_value()) {
            static_cast<void>(drones_->pack_device(
                *device, projection * view, camera.position(), realistic_));
        } else
#endif
        {
            static_cast<void>(drones_->pack(
                frame, projection * view, camera.position(), realistic_));
        }
    }

    {
        ScopedCpuTimer timer(profiler_, Stage::shadow);
        ScopedGpuTimer gpu_timer(shadow_gpu_timer_);
        drones_->draw_shadow(shadows_enabled_);
    }

    {
        ScopedCpuTimer timer(profiler_, Stage::opaque);
        ScopedGpuTimer gpu_timer(opaque_gpu_timer_);
        glViewport(0, 0, width, height);
        glClearColor(0.025F, 0.055F, 0.075F, 1.0F);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        sky_->advance(delta_seconds);
        if (realistic_) {
            sky_->draw_background(view, projection);
        }
        terrain_->draw(view, projection, realistic_, drones_->shadow_texture(),
                       drones_->light_view_projection(), shadows_enabled_);
        obstacles_->draw(view, projection, *sky_, realistic_);
        drones_->draw_opaque(view, projection, *sky_, animation_time_seconds_,
                             shadows_enabled_);
    }
}

}  // namespace drone::render
