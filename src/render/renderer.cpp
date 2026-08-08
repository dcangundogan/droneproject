#include "render/renderer.hpp"

#include "render/camera.hpp"
#include "render/profiler.hpp"
#include "render/obstacle_renderer.hpp"
#include "render/replay/source.hpp"
#include "render/sky.hpp"
#include "render/terrain.hpp"
#include "render/window.hpp"
#include "render/assets/manifests.hpp"

#include <glad/gl.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include <filesystem>

#include <glm/gtc/type_ptr.hpp>

namespace drone::render {
namespace {

// Yaw-only body orientation matches viewer/src/scene/Drones.tsx. The native
// scene is z-up, so rotation is directly about world Z with no axis remap.
constexpr std::string_view vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 2) in vec3 iPosition;
layout(location = 3) in float iYaw;
layout(location = 4) in vec4 iColor;

uniform mat4 uView;
uniform mat4 uProjection;

out vec4 vColor;

void main() {
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    vec3 body = aPosition * vec3(1.2, 1.2, 0.4);
    vec3 world = yaw * body + iPosition;
    gl_Position = uProjection * uView * vec4(world, 1.0);
    vColor = iColor;
}
)glsl";

constexpr std::string_view fragment_shader = R"glsl(#version 450 core
in vec4 vColor;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = vColor;
}
)glsl";

constexpr std::array<float, 24> cube_vertices{
    -0.5F, -0.5F, -0.5F,  0.5F, -0.5F, -0.5F,
     0.5F,  0.5F, -0.5F, -0.5F,  0.5F, -0.5F,
    -0.5F, -0.5F,  0.5F,  0.5F, -0.5F,  0.5F,
     0.5F,  0.5F,  0.5F, -0.5F,  0.5F,  0.5F,
};

constexpr std::array<std::uint16_t, 36> cube_indices{
    0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7,
    0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2,
    0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5,
};

}  // namespace

Renderer::Renderer(Window& window, Profiler& profiler,
                   const std::filesystem::path& asset_dir, bool realistic)
    : window_(window), profiler_(profiler), opaque_gpu_timer_(profiler, Stage::opaque),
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
      realistic_(realistic), program_(vertex_shader, fragment_shader) {
    glCreateVertexArrays(1, &vao_);
    glCreateBuffers(1, &vertex_buffer_);
    glCreateBuffers(1, &index_buffer_);
    glNamedBufferStorage(vertex_buffer_, static_cast<GLsizeiptr>(sizeof(cube_vertices)),
                         cube_vertices.data(), 0);
    glNamedBufferStorage(index_buffer_, static_cast<GLsizeiptr>(sizeof(cube_indices)),
                         cube_indices.data(), 0);

    glVertexArrayVertexBuffer(vao_, 0, vertex_buffer_, 0, 3 * sizeof(float));
    glEnableVertexArrayAttrib(vao_, 0);
    glVertexArrayAttribFormat(vao_, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao_, 0, 0);
    glVertexArrayElementBuffer(vao_, index_buffer_);

    glEnableVertexArrayAttrib(vao_, 2);
    glVertexArrayAttribFormat(vao_, 2, 3, GL_FLOAT, GL_FALSE,
                              static_cast<GLuint>(offsetof(Instance, pos)));
    glVertexArrayAttribBinding(vao_, 2, 1);
    glEnableVertexArrayAttrib(vao_, 3);
    glVertexArrayAttribFormat(vao_, 3, 1, GL_FLOAT, GL_FALSE,
                              static_cast<GLuint>(offsetof(Instance, yaw)));
    glVertexArrayAttribBinding(vao_, 3, 1);
    glEnableVertexArrayAttrib(vao_, 4);
    glVertexArrayAttribFormat(vao_, 4, 4, GL_UNSIGNED_BYTE, GL_TRUE,
                              static_cast<GLuint>(offsetof(Instance, rgba)));
    glVertexArrayAttribBinding(vao_, 4, 1);
    glVertexArrayBindingDivisor(vao_, 1, 1);

    view_uniform_ = program_.uniform("uView");
    projection_uniform_ = program_.uniform("uProjection");
    glEnable(GL_DEPTH_TEST);
}

Renderer::~Renderer() {
    if (index_buffer_ != 0) glDeleteBuffers(1, &index_buffer_);
    if (vertex_buffer_ != 0) glDeleteBuffers(1, &vertex_buffer_);
    if (vao_ != 0) glDeleteVertexArrays(1, &vao_);
}

void Renderer::set_source(ReplaySource* source) {
    source_ = source;
    if (source_ != nullptr) {
        instances_.reset(source_->current().count);
        obstacles_->set_obstacles(source_->obstacles());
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
    }

    if (frame.count > instances_.capacity()) instances_.reset(frame.count);
    {
        ScopedCpuTimer timer(profiler_, Stage::pack);
        if (frame.count != 0) {
            auto output = instances_.begin_write();
            const std::size_t count = std::min(frame.count, output.size());
            for (std::size_t i = 0; i < count; ++i) {
                output[i] = Instance{{frame.x[i], frame.y[i], frame.z[i]}, frame.yaw[i],
                                     status_color(frame.armed[i] != 0, frame.crashed[i] != 0)};
            }
            instances_.end_write(count);
        }
    }

    {
        ScopedCpuTimer timer(profiler_, Stage::opaque);
        ScopedGpuTimer gpu_timer(opaque_gpu_timer_);
        const int width = window_.width();
        const int height = window_.height();
        glViewport(0, 0, width, height);
        glClearColor(0.025F, 0.055F, 0.075F, 1.0F);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        camera.set_viewport(width, height);
        camera.update(frame_index);
        const auto view = camera.view();
        const auto projection = camera.projection();
        sky_->advance(delta_seconds);
        if (realistic_) {
            sky_->draw_background(view, projection);
        }
        terrain_->draw(view, projection, realistic_);
        obstacles_->draw(view, projection, *sky_, realistic_);
        if (frame.count != 0 && instances_.count() != 0) {
            program_.use();
            glUniformMatrix4fv(view_uniform_, 1, GL_FALSE, glm::value_ptr(view));
            glUniformMatrix4fv(projection_uniform_, 1, GL_FALSE,
                               glm::value_ptr(projection));
            glVertexArrayVertexBuffer(
                vao_, 1, instances_.buffer(),
                static_cast<GLintptr>(instances_.slot_offset_bytes()), sizeof(Instance));
            glBindVertexArray(vao_);
            const auto count = static_cast<GLsizei>(std::min<std::size_t>(
                instances_.count(), static_cast<std::size_t>(std::numeric_limits<GLsizei>::max())));
            glDrawElementsInstanced(GL_TRIANGLES, static_cast<GLsizei>(cube_indices.size()),
                                    GL_UNSIGNED_SHORT, nullptr, count);
            instances_.mark_draw_complete();
        }
    }
}

}  // namespace drone::render
