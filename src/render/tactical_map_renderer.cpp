#include "render/tactical_map_renderer.hpp"

#include "control/group_registry.hpp"
#include "render/gl/shader.hpp"
#include "render/selection_state.hpp"
#include "render/tactical_map_model.hpp"

#include <glad/gl.h>
#include <glm/vec2.hpp>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

namespace drone::render {
namespace {

constexpr std::string_view map_vertex_shader = R"glsl(
#version 450 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in uint aColor;
uniform vec2 uCenter;
uniform vec2 uHalfExtent;
flat out uint vColor;
flat out uint vDroneId;
void main() {
    vec2 ndc = (aPosition - uCenter) / uHalfExtent;
    gl_Position = vec4(ndc, 0.0, 1.0);
    gl_PointSize = 6.0;
    vColor = aColor;
    vDroneId = uint(gl_VertexID) + 1u;
}
)glsl";

constexpr std::string_view map_fragment_shader = R"glsl(
#version 450 core
layout(location = 0) out vec4 outColor;
layout(location = 1) out uint outDroneId;
flat in uint vColor;
flat in uint vDroneId;
void main() {
    vec2 p = gl_PointCoord * 2.0 - 1.0;
    if (dot(p, p) > 1.0) discard;
    outColor = vec4(
        float(vColor & 255u),
        float((vColor >> 8u) & 255u),
        float((vColor >> 16u) & 255u),
        float((vColor >> 24u) & 255u)) / 255.0;
    outDroneId = vDroneId;
}
)glsl";

constexpr std::uint32_t default_drone_color = 0xFFD8C9A3U;
constexpr std::uint32_t selected_drone_color = 0xFF4DE8FFU;

}  // namespace

struct TacticalMapRenderer::Impl {
    ShaderProgram program{map_vertex_shader, map_fragment_shader};
    GLuint framebuffer = 0;
    GLuint color_texture = 0;
    GLuint pick_texture = 0;
    GLuint vertex_array = 0;
    GLuint position_buffer = 0;
    GLuint color_buffer = 0;
    int width = 0;
    int height = 0;
    std::size_t capacity = 0;
    std::size_t count = 0;
    glm::vec2 last_center{};
    glm::vec2 last_half_extent{1.0F, 1.0F};
    int restore_width = 1;
    int restore_height = 1;
    double next_position_refresh = 0.0;
    bool device_update_requested = false;
    bool texture_dirty = true;
    bool device_storage = false;
    std::vector<TacticalMapPosition> host_positions;
    std::vector<std::uint32_t> host_colors;
    std::uint64_t color_group_revision = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t color_selection_revision = std::numeric_limits<std::uint64_t>::max();
    std::size_t color_count = std::numeric_limits<std::size_t>::max();

    Impl() {
        glCreateFramebuffers(1, &framebuffer);
        glCreateVertexArrays(1, &vertex_array);
    }

    ~Impl() {
        if (position_buffer != 0) glDeleteBuffers(1, &position_buffer);
        if (color_buffer != 0) glDeleteBuffers(1, &color_buffer);
        if (color_texture != 0) glDeleteTextures(1, &color_texture);
        if (pick_texture != 0) glDeleteTextures(1, &pick_texture);
        if (framebuffer != 0) glDeleteFramebuffers(1, &framebuffer);
        if (vertex_array != 0) glDeleteVertexArrays(1, &vertex_array);
    }

    bool resize_target(int requested_width, int requested_height) {
        requested_width = std::max(requested_width, 1);
        requested_height = std::max(requested_height, 1);
        if (requested_width == width && requested_height == height) return false;
        if (color_texture != 0) glDeleteTextures(1, &color_texture);
        if (pick_texture != 0) glDeleteTextures(1, &pick_texture);
        glCreateTextures(GL_TEXTURE_2D, 1, &color_texture);
        glTextureStorage2D(
            color_texture, 1, GL_RGBA8, requested_width, requested_height);
        glTextureParameteri(color_texture, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(color_texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glCreateTextures(GL_TEXTURE_2D, 1, &pick_texture);
        glTextureStorage2D(
            pick_texture, 1, GL_R32UI, requested_width, requested_height);
        glTextureParameteri(pick_texture, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTextureParameteri(pick_texture, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glNamedFramebufferTexture(
            framebuffer, GL_COLOR_ATTACHMENT0, color_texture, 0);
        glNamedFramebufferTexture(
            framebuffer, GL_COLOR_ATTACHMENT1, pick_texture, 0);
        glNamedFramebufferDrawBuffer(framebuffer, GL_COLOR_ATTACHMENT0);
        if (glCheckNamedFramebufferStatus(framebuffer, GL_FRAMEBUFFER) !=
            GL_FRAMEBUFFER_COMPLETE) {
            throw std::runtime_error("could not create tactical map framebuffer");
        }
        width = requested_width;
        height = requested_height;
        texture_dirty = true;
        return true;
    }

    void reset_capacity(std::size_t requested, bool use_device) {
        requested = std::max<std::size_t>(requested, 1);
        if (requested <= capacity && use_device == device_storage) return;
        if (position_buffer != 0) glDeleteBuffers(1, &position_buffer);
        if (color_buffer != 0) glDeleteBuffers(1, &color_buffer);
        glCreateBuffers(1, &position_buffer);
        glNamedBufferStorage(
            position_buffer,
            static_cast<GLsizeiptr>(requested * sizeof(TacticalMapPosition)),
            nullptr, GL_DYNAMIC_STORAGE_BIT);
        glCreateBuffers(1, &color_buffer);
        glNamedBufferStorage(
            color_buffer,
            static_cast<GLsizeiptr>(requested * sizeof(std::uint32_t)),
            nullptr, GL_DYNAMIC_STORAGE_BIT);
        glVertexArrayVertexBuffer(
            vertex_array, 0, position_buffer, 0, sizeof(TacticalMapPosition));
        glEnableVertexArrayAttrib(vertex_array, 0);
        glVertexArrayAttribFormat(vertex_array, 0, 2, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(vertex_array, 0, 0);
        glVertexArrayVertexBuffer(
            vertex_array, 1, color_buffer, 0, sizeof(std::uint32_t));
        glEnableVertexArrayAttrib(vertex_array, 1);
        glVertexArrayAttribIFormat(vertex_array, 1, 1, GL_UNSIGNED_INT, 0);
        glVertexArrayAttribBinding(vertex_array, 1, 1);
        host_positions.resize(requested);
        host_colors.resize(requested);
        capacity = requested;
        device_storage = use_device;
        color_count = std::numeric_limits<std::size_t>::max();
        static_cast<void>(use_device);
    }

    bool update_colors(
        std::size_t drone_count, const GroupRegistry* groups,
        const SelectionState& selection) {
        const std::uint64_t group_revision = groups != nullptr
            ? groups->revision() : 0;
        if (color_count == drone_count &&
            color_group_revision == group_revision &&
            color_selection_revision == selection.revision()) {
            return false;
        }
        std::fill_n(host_colors.begin(), drone_count, default_drone_color);
        if (groups != nullptr) {
            for (const DroneGroup& group : groups->groups()) {
                for (const std::size_t index : group.indices) {
                    if (index < drone_count) host_colors[index] = group.color;
                }
            }
        }
        for (const std::size_t index : selection.indices()) {
            if (index < drone_count) host_colors[index] = selected_drone_color;
        }
        if (drone_count != 0) {
            glNamedBufferSubData(
                color_buffer, 0,
                static_cast<GLsizeiptr>(drone_count * sizeof(std::uint32_t)),
                host_colors.data());
        }
        color_count = drone_count;
        color_group_revision = group_revision;
        color_selection_revision = selection.revision();
        texture_dirty = true;
        return true;
    }

    bool update_positions(
        const FrameView& frame, std::optional<DeviceSwarmView> device,
        double wall_time_seconds) {
        constexpr double refresh_interval_seconds = 0.125;
        const std::size_t requested = device.has_value() ? device->count : frame.count;
        reset_capacity(requested, device.has_value());
        if (device.has_value()) {
            if (wall_time_seconds >= next_position_refresh) {
                device_update_requested = true;
                next_position_refresh = wall_time_seconds + refresh_interval_seconds;
            }
            return false;
        }
        if (wall_time_seconds < next_position_refresh && count == requested) {
            return false;
        }
        next_position_refresh = wall_time_seconds + refresh_interval_seconds;
        count = requested;
        if (count == 0) {
            texture_dirty = true;
            return true;
        }
        count = pack_tactical_map_positions(frame, host_positions);
        if (count != 0) {
            glNamedBufferSubData(
                position_buffer, 0,
                static_cast<GLsizeiptr>(count * sizeof(TacticalMapPosition)),
                host_positions.data());
        }
        texture_dirty = true;
        return true;
    }

    void draw(const TacticalMapView& view,
              int framebuffer_width, int framebuffer_height) {
        constexpr float background[]{0.025F, 0.045F, 0.060F, 1.0F};
        glClearNamedFramebufferfv(framebuffer, GL_COLOR, 0, background);
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
        glViewport(0, 0, width, height);
        const glm::vec2 center = view.center();
        const float visible_height = view.visible_width() *
            static_cast<float>(height) / static_cast<float>(width);
        last_center = center;
        last_half_extent = {
            view.visible_width() * 0.5F, visible_height * 0.5F};
        if (count != 0) {
            program.use();
            glUniform2f(program.uniform("uCenter"), center.x, center.y);
            glUniform2f(program.uniform("uHalfExtent"),
                        last_half_extent.x, last_half_extent.y);
            glBindVertexArray(vertex_array);
            glEnable(GL_PROGRAM_POINT_SIZE);
            glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(count));
        }
        // Hud rendering starts after the scene resolve, where framebuffer zero
        // and the full framebuffer viewport are the renderer contract.
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        restore_width = std::max(framebuffer_width, 1);
        restore_height = std::max(framebuffer_height, 1);
        glViewport(0, 0, this->restore_width, this->restore_height);
    }
};

TacticalMapRenderer::TacticalMapRenderer() : impl_(std::make_unique<Impl>()) {}
TacticalMapRenderer::~TacticalMapRenderer() = default;

void TacticalMapRenderer::render(
    const FrameView& frame, std::optional<DeviceSwarmView> device,
    const GroupRegistry* groups, const SelectionState& selection,
    const TacticalMapView& view, int width, int height,
    int restore_width, int restore_height, double wall_time_seconds) {
    static_cast<void>(impl_->resize_target(width, height));
    static_cast<void>(impl_->update_positions(frame, device, wall_time_seconds));
    static_cast<void>(impl_->update_colors(impl_->count, groups, selection));
    const glm::vec2 center = view.center();
    const glm::vec2 half_extent{
        view.visible_width() * 0.5F,
        view.visible_width() * 0.5F *
            static_cast<float>(impl_->height) / static_cast<float>(impl_->width)};
    if (center != impl_->last_center || half_extent != impl_->last_half_extent) {
        impl_->texture_dirty = true;
    }
    if (impl_->texture_dirty) {
        impl_->draw(view, restore_width, restore_height);
        impl_->texture_dirty = false;
    }
}

std::optional<std::size_t> TacticalMapRenderer::pick(
    float normalized_x, float normalized_y) noexcept {
    if (impl_->width <= 0 || impl_->height <= 0 ||
        normalized_x < 0.0F || normalized_x > 1.0F ||
        normalized_y < 0.0F || normalized_y > 1.0F) {
        return std::nullopt;
    }
    const int x = std::clamp(
        static_cast<int>(normalized_x * impl_->width), 0, impl_->width - 1);
    const int y = std::clamp(
        static_cast<int>((1.0F - normalized_y) * impl_->height),
        0, impl_->height - 1);
    constexpr GLuint no_pick[]{0U, 0U, 0U, 0U};
    constexpr GLenum pick_attachments[]{GL_NONE, GL_COLOR_ATTACHMENT1};
    glNamedFramebufferDrawBuffers(impl_->framebuffer, 2, pick_attachments);
    glClearNamedFramebufferuiv(impl_->framebuffer, GL_COLOR, 1, no_pick);
    glBindFramebuffer(GL_FRAMEBUFFER, impl_->framebuffer);
    glViewport(0, 0, impl_->width, impl_->height);
    impl_->program.use();
    glUniform2f(impl_->program.uniform("uCenter"),
                impl_->last_center.x, impl_->last_center.y);
    glUniform2f(impl_->program.uniform("uHalfExtent"),
                impl_->last_half_extent.x, impl_->last_half_extent.y);
    glBindVertexArray(impl_->vertex_array);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(impl_->count));
    glReadBuffer(GL_COLOR_ATTACHMENT1);
    GLuint encoded = 0;
    glReadPixels(x, y, 1, 1, GL_RED_INTEGER, GL_UNSIGNED_INT, &encoded);
    glNamedFramebufferDrawBuffer(impl_->framebuffer, GL_COLOR_ATTACHMENT0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, impl_->restore_width, impl_->restore_height);
    if (encoded == 0 || encoded - 1U >= impl_->count) return std::nullopt;
    return static_cast<std::size_t>(encoded - 1U);
}

unsigned int TacticalMapRenderer::texture() const noexcept {
    return impl_->color_texture;
}
int TacticalMapRenderer::width() const noexcept { return impl_->width; }
int TacticalMapRenderer::height() const noexcept { return impl_->height; }
unsigned int TacticalMapRenderer::position_buffer() const noexcept {
    return impl_->device_storage ? impl_->position_buffer : 0U;
}
std::size_t TacticalMapRenderer::capacity() const noexcept {
    return impl_->device_storage ? impl_->capacity : 0U;
}
void TacticalMapRenderer::publish_device_positions(std::size_t count) noexcept {
    if (impl_->device_storage) {
        impl_->count = std::min(count, impl_->capacity);
        impl_->texture_dirty = true;
    }
}
bool TacticalMapRenderer::consume_device_update_request() noexcept {
    const bool requested = impl_->device_update_requested;
    impl_->device_update_requested = false;
    return requested;
}

}  // namespace drone::render
