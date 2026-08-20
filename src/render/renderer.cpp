#include "render/renderer.hpp"

#include "render/camera.hpp"
#include "render/drone_renderer.hpp"
#include "render/environment/loader.hpp"
#include "render/environment/editor.hpp"
#include "render/profiler.hpp"
#include "render/obstacle_renderer.hpp"
#include "render/replay/source.hpp"
#include "render/live/source.hpp"
#include "render/sky.hpp"
#include "render/terrain.hpp"
#include "render/tactical_map_renderer.hpp"
#include "render/multisample_target.hpp"
#include "render/selection_state.hpp"
#include "render/window.hpp"
#include "render/assets/manifests.hpp"

#include <glad/gl.h>

#include <filesystem>
#include <algorithm>
#include <chrono>
#include <stdexcept>

#include <glm/gtc/type_ptr.hpp>

namespace drone::render {
namespace {

bool same_variant_override(const VariantOverride& a, const VariantOverride& b) {
    return a.scale == b.scale && a.offset == b.offset && a.yaw_deg == b.yaw_deg;
}

bool same_obstacle_assets(const EnvironmentPack& a, const EnvironmentPack& b) {
    if (a.obstacles.subtypes.size() != b.obstacles.subtypes.size()) return false;
    for (const auto& [name, left] : a.obstacles.subtypes) {
        const auto found = b.obstacles.subtypes.find(name);
        if (found == b.obstacles.subtypes.end()) return false;
        const auto& right = found->second;
        if (resolve_environment_asset(a, left.folder) !=
                resolve_environment_asset(b, right.folder) ||
            left.scale != right.scale || left.variants != right.variants ||
            left.sizing != right.sizing || left.extension != right.extension ||
            left.variant_overrides.size() != right.variant_overrides.size()) {
            return false;
        }
        for (std::size_t index = 0; index < left.variant_overrides.size(); ++index) {
            if (!same_variant_override(
                    left.variant_overrides[index], right.variant_overrides[index])) {
                return false;
            }
        }
    }
    return true;
}

bool same_terrain_assets(const EnvironmentPack& a, const EnvironmentPack& b) {
    return a.terrain.world_size == b.terrain.world_size &&
        a.terrain.max_height == b.terrain.max_height &&
        a.terrain.segments == b.terrain.segments &&
        resolve_environment_asset(a, a.terrain.heightmap) ==
            resolve_environment_asset(b, b.terrain.heightmap) &&
        resolve_environment_asset(a, a.terrain.albedo) ==
            resolve_environment_asset(b, b.terrain.albedo);
}

bool same_sky_asset(const EnvironmentPack& a, const EnvironmentPack& b) {
    return resolve_environment_asset(a, a.sky.hdr) ==
        resolve_environment_asset(b, b.sky.hdr);
}

}  // namespace

Renderer::Renderer(Window& window, Profiler& profiler, SelectionState& selection,
                   const std::filesystem::path& asset_dir, bool realistic,
                   bool shadows_enabled, std::string_view initial_environment,
                   int msaa_samples, QualityPreset quality)
    : window_(window), profiler_(profiler), selection_(selection),
      shadow_gpu_timer_(profiler, Stage::shadow),
      opaque_gpu_timer_(profiler, Stage::opaque),
      environment_loader_(std::make_unique<EnvironmentLoader>()),
      tactical_map_(std::make_unique<TacticalMapRenderer>()),
      drones_(std::make_unique<DroneRenderer>(asset_dir)),
      multisample_target_(std::make_unique<MultisampleTarget>(msaa_samples)),
      realistic_(realistic), shadows_enabled_(shadows_enabled), quality_(quality) {
    const auto directories = discover_environment_packs(asset_dir / "environments");
    if (directories.empty()) {
        throw std::runtime_error("no environment packs found");
    }
    environment_choices_.reserve(directories.size());
    for (const auto& directory : directories) {
        const auto pack = load_environment_pack(directory);
        environment_choices_.push_back({directory, pack.id, pack.name});
    }
    const auto selected = std::ranges::find(
        environment_choices_, initial_environment, &EnvironmentChoice::id);
    if (selected == environment_choices_.end()) {
        throw std::invalid_argument(
            "unknown environment pack: " + std::string(initial_environment));
    }
    active_environment_index_ = static_cast<std::size_t>(
        std::distance(environment_choices_.begin(), selected));
    environment_ = load_environment_pack(selected->directory);
    sky_ = std::make_unique<Sky>(
        resolve_environment_asset(environment_, environment_.sky.hdr),
        environment_.sky.exposure);
    terrain_ = std::make_unique<Terrain>(environment_.directory, environment_.terrain);
    terrain_->set_quality(quality_);
    obstacles_ = std::make_unique<ObstacleRenderer>(
        environment_.directory, environment_.obstacles);
    obstacles_->set_obstacles(environment_.obstacle_placements);
    editor_ = std::make_unique<EnvironmentEditor>(
        environment_, [this](const EnvironmentPack& pack, EditorChange change) {
            apply_editor_pack(pack, change);
        });
    drones_->set_sun_direction(environment_.sky);
    obstacle_generation_ = 1;
    glEnable(GL_DEPTH_TEST);
}

Renderer::~Renderer() = default;

TacticalMapRenderer& Renderer::tactical_map() noexcept {
    return *tactical_map_;
}

int Renderer::msaa_samples() const noexcept {
    return multisample_target_->samples();
}

int Renderer::maximum_msaa_samples() const noexcept {
    return multisample_target_->maximum_samples();
}

void Renderer::set_msaa_samples(int samples) {
    multisample_target_->set_samples(samples);
}

void Renderer::set_quality(QualityPreset quality) {
    const QualitySettings settings = quality_settings(quality);
    multisample_target_->set_samples(settings.msaa_samples);
    shadows_enabled_ = true;
    quality_ = quality;
    terrain_->set_quality(quality_);
}

void Renderer::set_source(ReplaySource* source) {
    source_ = source;
    live_source_ = nullptr;
    if (source_ != nullptr) {
        drones_->reset(source_->current().count);
    }
    obstacles_->set_obstacles(environment_.obstacle_placements);
}

void Renderer::set_live_source(LiveSource* source) {
    live_source_ = source;
    source_ = nullptr;
    if (live_source_ != nullptr) {
        live_source_->set_default_altitude(environment_.spawn.default_altitude);
        live_source_->set_obstacles(environment_.obstacle_placements);
        obstacle_generation_ = live_source_->obstacle_generation();
        obstacles_->set_obstacles(environment_.obstacle_placements);
        if (!live_source_->device_state().has_value()) {
            drones_->reset(live_source_->count());
        }
    }
}

std::size_t Renderer::environment_count() const noexcept {
    return environment_choices_.size();
}

std::string_view Renderer::environment_name(std::size_t index) const noexcept {
    return index < environment_choices_.size()
        ? std::string_view(environment_choices_[index].name) : std::string_view{};
}

std::string_view Renderer::environment_id(std::size_t index) const noexcept {
    return index < environment_choices_.size()
        ? std::string_view(environment_choices_[index].id) : std::string_view{};
}

bool Renderer::request_environment(std::size_t index) {
    if (index >= environment_choices_.size() ||
        index == active_environment_index_ || pending_environment_index_.has_value()) {
        return false;
    }
    environment_error_.clear();
    if (!environment_loader_->request(environment_choices_[index].directory)) return false;
    pending_environment_index_ = index;
    return true;
}

bool Renderer::request_environment(std::string_view id) {
    const auto found = std::ranges::find(environment_choices_, id, &EnvironmentChoice::id);
    return found != environment_choices_.end() && request_environment(
        static_cast<std::size_t>(std::distance(environment_choices_.begin(), found)));
}

bool Renderer::environment_loading() const noexcept {
    return environment_loader_->loading();
}

void Renderer::install_environment(EnvironmentPack pack) {
    const bool reuse_sky = same_sky_asset(environment_, pack);
    const bool reuse_terrain = same_terrain_assets(environment_, pack);
    const bool reuse_obstacles = same_obstacle_assets(environment_, pack);

    std::unique_ptr<Sky> sky;
    std::unique_ptr<Terrain> terrain;
    std::unique_ptr<ObstacleRenderer> obstacles;
    if (!reuse_sky) {
        sky = std::make_unique<Sky>(
            resolve_environment_asset(pack, pack.sky.hdr), pack.sky.exposure);
    }
    if (!reuse_terrain) {
        terrain = std::make_unique<Terrain>(pack.directory, pack.terrain);
    }
    if (!reuse_obstacles) {
        obstacles = std::make_unique<ObstacleRenderer>(pack.directory, pack.obstacles);
        obstacles->set_obstacles(pack.obstacle_placements);
    }

    if (sky) sky_.swap(sky);
    else sky_->set_exposure(pack.sky.exposure);
    if (terrain) terrain_.swap(terrain);
    else terrain_->set_albedo_repeat(pack.terrain.albedo_repeat);
    terrain_->set_quality(quality_);
    if (obstacles) obstacles_.swap(obstacles);
    else obstacles_->set_obstacles(pack.obstacle_placements);

    environment_ = std::move(pack);
    if (editor_ != nullptr) editor_->reset(environment_);
    drones_->set_sun_direction(environment_.sky);
    if (live_source_ != nullptr) {
        live_source_->set_default_altitude(environment_.spawn.default_altitude);
        live_source_->set_obstacles(environment_.obstacle_placements);
        obstacle_generation_ = live_source_->obstacle_generation();
    } else {
        ++obstacle_generation_;
    }
}

EnvironmentEditor& Renderer::editor() noexcept { return *editor_; }

const EnvironmentEditor& Renderer::editor() const noexcept { return *editor_; }

void Renderer::apply_editor_pack(
    const EnvironmentPack& pack, EditorChange change) {
    environment_ = pack;
    if (change == EditorChange::terrain || change == EditorChange::all) {
        terrain_ = std::make_unique<Terrain>(environment_.directory, environment_.terrain);
        terrain_->set_quality(quality_);
    }
    if (change == EditorChange::obstacles || change == EditorChange::all) {
        obstacles_->set_obstacles(environment_.obstacle_placements);
        if (live_source_ != nullptr) {
            live_source_->set_obstacles(environment_.obstacle_placements);
            obstacle_generation_ = live_source_->obstacle_generation();
        } else {
            ++obstacle_generation_;
        }
    }
}

std::optional<std::size_t> Renderer::pick_obstacle(
    const Camera& camera, int x, int y) {
    return obstacles_->pick(camera.view(), camera.projection(),
                            window_.width(), window_.height(), x,
                            window_.height() - 1 - y);
}

float Renderer::terrain_height_at(float x, float y) const noexcept {
    return terrain_->height_at(x, y);
}

bool Renderer::save_environment() {
    try {
        editor_->save();
        editor_message_ = "Saved " + environment_.id + "/pack.json";
        return true;
    } catch (const std::exception& error) {
        editor_message_ = error.what();
        return false;
    }
}

bool Renderer::save_environment_as(std::string_view id, std::string name) {
    try {
        EnvironmentPack saved = editor_->save_as(id, std::move(name));
        const auto existing = std::ranges::find(environment_choices_, saved.id,
                                                &EnvironmentChoice::id);
        if (existing == environment_choices_.end()) {
            environment_choices_.push_back({saved.directory, saved.id, saved.name});
            active_environment_index_ = environment_choices_.size() - 1;
        } else {
            existing->name = saved.name;
            active_environment_index_ = static_cast<std::size_t>(
                std::distance(environment_choices_.begin(), existing));
        }
        install_environment(std::move(saved));
        editor_message_ = "Saved new pack " + std::string(id);
        return true;
    } catch (const std::exception& error) {
        editor_message_ = error.what();
        return false;
    }
}

void Renderer::poll_environment(std::uint64_t frame_index) {
    if (!pending_environment_index_.has_value()) return;
    try {
        auto ready = environment_loader_->poll();
        if (!ready.has_value()) return;
        const auto started = std::chrono::steady_clock::now();
        install_environment(std::move(*ready));
        last_environment_swap_ms_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        last_environment_swap_frame_ = frame_index;
        active_environment_index_ = *pending_environment_index_;
        pending_environment_index_.reset();
    } catch (const std::exception& error) {
        environment_error_ = error.what();
        pending_environment_index_.reset();
    }
}

void Renderer::draw(Camera& camera, std::uint64_t frame_index,
                    float delta_seconds) {
    poll_environment(frame_index);
    FrameView frame{};
    {
        ScopedCpuTimer timer(profiler_, Stage::replay);
        if (source_ != nullptr) frame = source_->current();
        else if (live_source_ != nullptr) frame = live_source_->current();
    }
    selection_.trim(frame.count);

    const int width = window_.width();
    const int height = window_.height();
    obstacles_->prepare_picking(width, height);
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
            drones_->set_tactical_map_buffer(
                tactical_map_->position_buffer(), tactical_map_->capacity());
            const bool update_map =
                tactical_map_->consume_device_update_request();
            static_cast<void>(drones_->pack_device(
                *device, projection * view, camera.position(), realistic_,
                update_map));
            if (update_map) {
                tactical_map_->publish_device_positions(device->count);
            }
            drones_->pack_selection_device(*device, selection_);
        } else
#endif
        {
            static_cast<void>(drones_->pack(
                frame, projection * view, camera.position(), realistic_));
            drones_->pack_selection(frame, selection_);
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
        multisample_target_->begin(width, height);
        glViewport(0, 0, width, height);
        glClearColor(environment_.lighting.fog_color[0],
                     environment_.lighting.fog_color[1],
                     environment_.lighting.fog_color[2], 1.0F);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        sky_->advance(delta_seconds);
        if (realistic_) {
            sky_->draw_background(
                view, projection, quality_, environment_.lighting.fog_color);
        }
        terrain_->draw(view, projection, realistic_, drones_->shadow_texture(),
                       drones_->light_view_projection(), shadows_enabled_,
                       environment_.sky, environment_.lighting);
        obstacles_->draw(view, projection, *sky_, realistic_, environment_.sky,
                         environment_.lighting, quality_);
        if (hitboxes_visible_ && realistic_) {
            obstacles_->draw_hitboxes(view, projection);
        }
        drones_->draw_opaque(view, projection, *sky_, animation_time_seconds_,
                              shadows_enabled_, environment_.sky,
                              environment_.lighting, quality_);
        drones_->draw_selection(view, projection, width, height);
    }
    multisample_target_->resolve(width, height);
}

}  // namespace drone::render
