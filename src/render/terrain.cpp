#include "render/terrain.hpp"

#include "render/assets/heightmap.hpp"
#include "render/gl/shader.hpp"
#include "render/visual_quality.hpp"

#include <glad/gl.h>
#include <stb_image.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_inverse.hpp>

namespace drone::render {
namespace {

constexpr std::string_view terrain_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in vec2 aUv;

uniform mat4 uView;
uniform mat4 uProjection;
uniform sampler2D uHeightmap;
uniform float uMaxHeight;
uniform mat4 uLightViewProjection;

out vec2 vUv;
out vec4 vLightPosition;
out vec3 vWorldPosition;

void main() {
    float z = texture(uHeightmap, aUv).r * uMaxHeight;
    vec4 world = vec4(aPosition, z, 1.0);
    gl_Position = uProjection * uView * world;
    vLightPosition = uLightViewProjection * world;
    vWorldPosition = world.xyz;
    vUv = aUv;
}
)glsl";

constexpr std::string_view terrain_fragment_shader = R"glsl(#version 450 core
in vec2 vUv;
in vec4 vLightPosition;
in vec3 vWorldPosition;
layout(location = 0) out vec4 outColor;

uniform sampler2D uAlbedo;
uniform sampler2D uNormalMap;
uniform float uAlbedoRepeat;
uniform sampler2DShadow uShadowMap;
uniform bool uShadowsEnabled;
uniform vec3 uSunDirection;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uAmbientColor;
uniform float uAmbientIntensity;
uniform vec3 uCameraPosition;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform float uAmbientBoost;
uniform float uMaxHeight;
uniform int uArtQuality;
uniform int uShadowKernelRadius;

vec3 neutralToneMap(vec3 color) {
    const float startCompression = 0.76;
    const float desaturation = 0.15;
    float x = min(color.r, min(color.g, color.b));
    float offset = x < 0.08 ? x - 6.25 * x * x : 0.04;
    color -= offset;
    float peak = max(color.r, max(color.g, color.b));
    if (peak >= startCompression) {
        float d = 1.0 - startCompression;
        float newPeak = 1.0 - d * d / (peak + d - startCompression);
        color *= newPeak / peak;
        float g = 1.0 - 1.0 / (desaturation * (peak - newPeak) + 1.0);
        color = mix(color, vec3(newPeak), g);
    }
    return color;
}

void main() {
    vec2 detailUv = vUv * uAlbedoRepeat;
    mat2 rotation = mat2(0.819152, 0.573576, -0.573576, 0.819152);
    vec3 detailA = texture(uAlbedo, detailUv).rgb;
    vec3 detailB = texture(uAlbedo, rotation * detailUv * 0.731 + vec2(19.7, 7.3)).rgb;
    float macro = 0.5 + 0.25 * sin(vUv.x * 31.0) +
                  0.25 * sin(vUv.y * 23.0 + vUv.x * 11.0);
    vec3 macroTint = mix(vec3(0.88, 0.93, 0.82), vec3(1.08, 1.02, 0.91),
                         clamp(macro, 0.0, 1.0));
    vec3 albedo = mix(detailA, detailB, 0.22) * macroTint;
    vec3 normal = normalize(texture(uNormalMap, vUv).xyz * 2.0 - 1.0);
    float roughness = 0.92;
    if (uArtQuality > 0) {
        float slope = 1.0 - clamp(normal.z, 0.0, 1.0);
        float heightMix = clamp(vWorldPosition.z / max(uMaxHeight, 0.001), 0.0, 1.0);
        float patchNoise = 0.5 + 0.5 * sin(vWorldPosition.x * 0.071 +
                                           sin(vWorldPosition.y * 0.053));
        vec3 dryGrass = albedo * vec3(1.08, 1.02, 0.82);
        vec3 lowGrass = albedo * vec3(0.82, 1.02, 0.78);
        vec3 earth = vec3(0.28, 0.23, 0.14) * (0.78 + 0.22 * patchNoise);
        vec3 rock = vec3(0.38, 0.40, 0.36) * (0.82 + 0.18 * patchNoise);
        albedo = mix(lowGrass, dryGrass, smoothstep(0.18, 0.82, heightMix));
        albedo = mix(albedo, earth, smoothstep(0.28, 0.62, slope) * 0.55);
        albedo = mix(albedo, rock, smoothstep(0.62, 0.92, slope) * 0.72);
        albedo *= mix(0.94, 1.06, patchNoise);
        roughness = mix(0.98, 0.68, patchNoise * (1.0 - slope));
    }
    vec3 sun = normalize(uSunDirection);
    float visibility = 1.0;
    if (uShadowsEnabled) {
        vec3 projected = vLightPosition.xyz / vLightPosition.w;
        projected = projected * 0.5 + 0.5;
        if (projected.z > 0.0 && projected.z < 1.0) {
            float bias = max(0.0005 * (1.0 - dot(normal, sun)), 0.0001);
            vec2 texel = 1.0 / vec2(textureSize(uShadowMap, 0));
            visibility = 0.0;
            if (uShadowKernelRadius <= 1) {
                for (int y = -1; y <= 1; ++y) {
                    for (int x = -1; x <= 1; ++x) {
                        visibility += texture(
                            uShadowMap,
                            vec3(projected.xy + vec2(x, y) * texel,
                                 projected.z - bias));
                    }
                }
                visibility /= 9.0;
            } else {
                for (int y = -2; y <= 2; ++y) {
                    for (int x = -2; x <= 2; ++x) {
                        visibility += texture(
                            uShadowMap,
                            vec3(projected.xy + vec2(x, y) * texel,
                                 projected.z - bias));
                    }
                }
                visibility /= 25.0;
            }
        }
    }
    float ambientBoost = uArtQuality == 0 ? 1.0 : uAmbientBoost;
    vec3 light = uAmbientColor * uAmbientIntensity * ambientBoost +
        uSunColor * uSunIntensity * max(dot(normal, sun), 0.0) * visibility;
    vec3 lit = albedo * light;
    if (uArtQuality > 0) {
        vec3 viewDirection = normalize(uCameraPosition - vWorldPosition);
        vec3 halfDirection = normalize(sun + viewDirection);
        float specular = pow(max(dot(normal, halfDirection), 0.0),
                             mix(96.0, 5.0, roughness));
        lit += uSunColor * uSunIntensity * specular * 0.035 * visibility;
    }
    vec3 mapped = neutralToneMap(lit);
    if (uArtQuality > 0) {
        float distanceToCamera = length(uCameraPosition - vWorldPosition);
        float fog = 1.0 - exp(-uFogDensity * distanceToCamera);
        mapped = mix(mapped, uFogColor, clamp(fog, 0.0, 0.94));
    }
    outColor = vec4(pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2)), 1.0);
}
)glsl";

constexpr std::string_view solid_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
uniform mat4 uView;
uniform mat4 uProjection;
void main() {
    gl_Position = uProjection * uView * vec4(aPosition, 1.0);
}
)glsl";

constexpr std::string_view solid_fragment_shader = R"glsl(#version 450 core
uniform vec3 uColor;
layout(location = 0) out vec4 outColor;
void main() {
    outColor = vec4(uColor, 1.0);
}
)glsl";

constexpr std::string_view color_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aColor;
uniform mat4 uView;
uniform mat4 uProjection;
out vec3 vColor;
void main() {
    gl_Position = uProjection * uView * vec4(aPosition, 1.0);
    vColor = aColor;
}
)glsl";

constexpr std::string_view color_fragment_shader = R"glsl(#version 450 core
in vec3 vColor;
layout(location = 0) out vec4 outColor;
void main() {
    outColor = vec4(vColor, 1.0);
}
)glsl";

struct Mesh {
    GLuint vao = 0;
    GLuint vertex_buffer = 0;
    GLuint index_buffer = 0;
    GLsizei count = 0;
    GLenum primitive = GL_TRIANGLES;

    Mesh() = default;
    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;
    ~Mesh() {
        if (index_buffer != 0) glDeleteBuffers(1, &index_buffer);
        if (vertex_buffer != 0) glDeleteBuffers(1, &vertex_buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }
};

void create_indexed_mesh(
    Mesh& mesh,
    const void* vertices,
    std::size_t vertex_bytes,
    GLsizei stride,
    const std::vector<std::uint32_t>& indices,
    bool terrain_layout
) {
    if (indices.size() > static_cast<std::size_t>(std::numeric_limits<GLsizei>::max())) {
        throw std::runtime_error("terrain mesh exceeds OpenGL index-count range");
    }
    glCreateVertexArrays(1, &mesh.vao);
    glCreateBuffers(1, &mesh.vertex_buffer);
    glCreateBuffers(1, &mesh.index_buffer);
    glNamedBufferStorage(mesh.vertex_buffer, static_cast<GLsizeiptr>(vertex_bytes),
                         vertices, 0);
    glNamedBufferStorage(
        mesh.index_buffer,
        static_cast<GLsizeiptr>(indices.size() * sizeof(std::uint32_t)),
        indices.data(), 0);
    glVertexArrayVertexBuffer(mesh.vao, 0, mesh.vertex_buffer, 0, stride);
    glEnableVertexArrayAttrib(mesh.vao, 0);
    glVertexArrayAttribFormat(mesh.vao, 0, terrain_layout ? 2 : 3,
                              GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(mesh.vao, 0, 0);
    if (terrain_layout) {
        glEnableVertexArrayAttrib(mesh.vao, 1);
        glVertexArrayAttribFormat(mesh.vao, 1, 2, GL_FLOAT, GL_FALSE,
                                  2 * sizeof(float));
        glVertexArrayAttribBinding(mesh.vao, 1, 0);
    }
    glVertexArrayElementBuffer(mesh.vao, mesh.index_buffer);
    mesh.count = static_cast<GLsizei>(indices.size());
}

void create_terrain_grid(Mesh& mesh, float world_size, int segment_count) {
    const int segments = std::clamp(segment_count, 1, 2048);
    const int side = segments + 1;
    std::vector<float> vertices;
    vertices.reserve(static_cast<std::size_t>(side) *
                     static_cast<std::size_t>(side) * 4);
    const float half = world_size * 0.5F;
    for (int y = 0; y < side; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(segments);
        for (int x = 0; x < side; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(segments);
            vertices.insert(vertices.end(), {
                u * world_size - half, v * world_size - half, u, v});
        }
    }
    std::vector<std::uint32_t> indices;
    indices.reserve(static_cast<std::size_t>(segments) *
                    static_cast<std::size_t>(segments) * 6);
    for (int y = 0; y < segments; ++y) {
        for (int x = 0; x < segments; ++x) {
            const auto a = static_cast<std::uint32_t>(y * side + x);
            const auto b = a + 1;
            const auto c = a + static_cast<std::uint32_t>(side);
            const auto d = c + 1;
            indices.insert(indices.end(), {a, b, d, a, d, c});
        }
    }
    create_indexed_mesh(mesh, vertices.data(), vertices.size() * sizeof(float),
                        4 * sizeof(float), indices, true);
}

void create_frame(Mesh& mesh, float world_size) {
    // Terrain.tsx:157-174: the shipped "skirt" is a flat frame. The earlier
    // oversized plane underneath z-fought wherever terrain approached zero,
    // producing stipple that looked like spurious shadows.
    const float inner = world_size * 0.5F;
    const float outer = world_size * 5.0F;
    constexpr float z = -0.05F;
    const std::array<float, 24> vertices{
        -outer, -outer, z, outer, -outer, z,
         outer,  outer, z, -outer,  outer, z,
        -inner, -inner, z, inner, -inner, z,
         inner,  inner, z, -inner,  inner, z,
    };
    const std::vector<std::uint32_t> indices{
        0, 1, 5, 0, 5, 4,
        1, 2, 6, 1, 6, 5,
        2, 3, 7, 2, 7, 6,
        3, 0, 4, 3, 4, 7,
    };
    create_indexed_mesh(mesh, vertices.data(), sizeof(vertices),
                        3 * sizeof(float), indices, false);
}

void create_fallback_plane(Mesh& mesh, float world_size) {
    const float half = world_size * 0.5F;
    constexpr float z = -0.02F;
    const std::array<float, 12> vertices{
        -half, -half, z, half, -half, z,
         half,  half, z, -half,  half, z,
    };
    const std::vector<std::uint32_t> indices{0, 1, 2, 0, 2, 3};
    create_indexed_mesh(mesh, vertices.data(), sizeof(vertices),
                        3 * sizeof(float), indices, false);
}

void create_fallback_grid(Mesh& mesh, float world_size) {
    // Terrain.tsx:67-77: 60 divisions, center lines 0x112211 and regular
    // lines 0x0d1a0d over a 400 m debug plane.
    constexpr int divisions = 60;
    const float half = world_size * 0.5F;
    constexpr float z = -0.015F;
    std::vector<float> vertices;
    vertices.reserve(static_cast<std::size_t>(divisions + 1) * 4 * 6);
    for (int index = 0; index <= divisions; ++index) {
        const float coordinate = -half + world_size *
            static_cast<float>(index) / static_cast<float>(divisions);
        const bool center = index == divisions / 2;
        const std::array<float, 3> color = center
            ? std::array<float, 3>{17.0F / 255.0F, 34.0F / 255.0F, 17.0F / 255.0F}
            : std::array<float, 3>{13.0F / 255.0F, 26.0F / 255.0F, 13.0F / 255.0F};
        vertices.insert(vertices.end(),
                        {-half, coordinate, z, color[0], color[1], color[2],
                          half, coordinate, z, color[0], color[1], color[2],
                         coordinate, -half, z, color[0], color[1], color[2],
                         coordinate,  half, z, color[0], color[1], color[2]});
    }
    glCreateVertexArrays(1, &mesh.vao);
    glCreateBuffers(1, &mesh.vertex_buffer);
    glNamedBufferStorage(
        mesh.vertex_buffer,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(float)),
        vertices.data(), 0);
    glVertexArrayVertexBuffer(mesh.vao, 0, mesh.vertex_buffer, 0,
                              6 * sizeof(float));
    glEnableVertexArrayAttrib(mesh.vao, 0);
    glVertexArrayAttribFormat(mesh.vao, 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(mesh.vao, 0, 0);
    glEnableVertexArrayAttrib(mesh.vao, 1);
    glVertexArrayAttribFormat(mesh.vao, 1, 3, GL_FLOAT, GL_FALSE,
                              3 * sizeof(float));
    glVertexArrayAttribBinding(mesh.vao, 1, 0);
    mesh.count = static_cast<GLsizei>(vertices.size() / 6);
    mesh.primitive = GL_LINES;
}

[[nodiscard]] GLuint create_texture(
    GLenum internal_format, int width, int height,
    GLenum format, GLenum type, const void* pixels, bool repeat,
    bool mipmapped
) {
    GLuint texture = 0;
    glCreateTextures(GL_TEXTURE_2D, 1, &texture);
    const int levels = mipmapped ? mip_level_count(width, height) : 1;
    glTextureStorage2D(texture, levels, internal_format, width, height);
    glTextureSubImage2D(texture, 0, 0, 0, width, height,
                        format, type, pixels);
    if (mipmapped) glGenerateTextureMipmap(texture);
    glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER,
                        mipmapped ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(texture, GL_TEXTURE_WRAP_S,
                        repeat ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    glTextureParameteri(texture, GL_TEXTURE_WRAP_T,
                        repeat ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    if (mipmapped && (GLAD_GL_EXT_texture_filter_anisotropic ||
                      GLAD_GL_ARB_texture_filter_anisotropic)) {
        float maximum = 1.0F;
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maximum);
        glTextureParameterf(
            texture, GL_TEXTURE_MAX_ANISOTROPY_EXT,
            std::min(maximum, 8.0F));
    }
    return texture;
}

}  // namespace

struct Terrain::Impl {
    ShaderProgram terrain_program{terrain_vertex_shader, terrain_fragment_shader};
    ShaderProgram solid_program{solid_vertex_shader, solid_fragment_shader};
    ShaderProgram color_program{color_vertex_shader, color_fragment_shader};
    Mesh terrain;
    Mesh frame;
    Mesh fallback_plane;
    Mesh fallback_grid;
    GLuint height_texture = 0;
    GLuint normal_texture = 0;
    GLuint albedo_texture = 0;
    float max_height = 2.0F;
    float world_size = 400.0F;
    int heightmap_width = 0;
    int heightmap_height = 0;
    std::vector<unsigned char> height_samples;
    float albedo_repeat = 90.0F;
    bool fallback = true;
    QualityPreset quality = QualityPreset::low;

    Impl(const std::filesystem::path& asset_dir, const TerrainManifest& manifest)
        : max_height(manifest.max_height), albedo_repeat(manifest.albedo_repeat) {
        world_size = manifest.world_size > 0.0F
            ? manifest.world_size : 400.0F;
        create_terrain_grid(terrain, world_size, manifest.segments);
        create_frame(frame, world_size);
        create_fallback_plane(fallback_plane, world_size);
        create_fallback_grid(fallback_grid, world_size);

        try {
            if (manifest.heightmap.empty() || manifest.albedo.empty()) {
                return;
            }
            const Heightmap heightmap = load_heightmap(asset_dir / manifest.heightmap);
            heightmap_width = heightmap.width;
            heightmap_height = heightmap.height;
            height_samples = heightmap.red;
            const auto normals = derive_normal_map(
                heightmap, manifest.max_height, world_size);
            if (normals.empty()) {
                return;
            }
            height_texture = create_texture(
                GL_R8, heightmap.width, heightmap.height, GL_RED,
                GL_UNSIGNED_BYTE, heightmap.red.data(), false, false);
            normal_texture = create_texture(
                GL_RGBA8, heightmap.width, heightmap.height, GL_RGBA,
                GL_UNSIGNED_BYTE, normals.data(), false, true);

            int width = 0;
            int height = 0;
            int channels = 0;
            using Pixels = std::unique_ptr<unsigned char, decltype(&stbi_image_free)>;
            const std::string albedo_path = (asset_dir / manifest.albedo).string();
            Pixels albedo{
                stbi_load(albedo_path.c_str(), &width, &height, &channels, 4),
                &stbi_image_free};
            if (!albedo || width <= 0 || height <= 0) {
                return;
            }
            albedo_texture = create_texture(
                GL_SRGB8_ALPHA8, width, height, GL_RGBA,
                GL_UNSIGNED_BYTE, albedo.get(), true, true);
            fallback = false;
        } catch (const std::runtime_error&) {
            fallback = true;
        }
    }

    [[nodiscard]] float height_at(float x, float y) const noexcept {
        if (fallback || height_samples.empty() || world_size <= 0.0F) return 0.0F;
        const float u = std::clamp(x / world_size + 0.5F, 0.0F, 1.0F);
        const float v = std::clamp(y / world_size + 0.5F, 0.0F, 1.0F);
        const float px = u * static_cast<float>(heightmap_width - 1);
        const float py = v * static_cast<float>(heightmap_height - 1);
        const int x0 = static_cast<int>(std::floor(px));
        const int y0 = static_cast<int>(std::floor(py));
        const int x1 = std::min(x0 + 1, heightmap_width - 1);
        const int y1 = std::min(y0 + 1, heightmap_height - 1);
        const float tx = px - static_cast<float>(x0);
        const float ty = py - static_cast<float>(y0);
        const auto sample = [&](int sx, int sy) {
            return static_cast<float>(height_samples[
                static_cast<std::size_t>(sy * heightmap_width + sx)]) / 255.0F;
        };
        return glm::mix(glm::mix(sample(x0, y0), sample(x1, y0), tx),
                        glm::mix(sample(x0, y1), sample(x1, y1), tx), ty) * max_height;
    }

    void set_quality(QualityPreset value) noexcept {
        quality = value;
        if (albedo_texture == 0) return;
        if (GLAD_GL_EXT_texture_filter_anisotropic ||
            GLAD_GL_ARB_texture_filter_anisotropic) {
            float maximum = 1.0F;
            glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maximum);
            glTextureParameterf(
                albedo_texture, GL_TEXTURE_MAX_ANISOTROPY_EXT,
                std::min(maximum, quality_settings(quality).anisotropy));
        }
    }

    ~Impl() {
        if (albedo_texture != 0) glDeleteTextures(1, &albedo_texture);
        if (normal_texture != 0) glDeleteTextures(1, &normal_texture);
        if (height_texture != 0) glDeleteTextures(1, &height_texture);
    }

    void draw_solid(const Mesh& mesh, const glm::mat4& view,
                    const glm::mat4& projection,
                    const std::array<float, 3>& color) const {
        solid_program.use();
        glUniformMatrix4fv(solid_program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(solid_program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glUniform3fv(solid_program.uniform("uColor"), 1, color.data());
        glBindVertexArray(mesh.vao);
        glDrawElements(mesh.primitive, mesh.count, GL_UNSIGNED_INT, nullptr);
    }

    void draw_fallback(const glm::mat4& view,
                       const glm::mat4& projection) const {
        draw_solid(fallback_plane, view, projection,
                   {10.0F / 255.0F, 20.0F / 255.0F, 16.0F / 255.0F});
        color_program.use();
        glUniformMatrix4fv(color_program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(color_program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glBindVertexArray(fallback_grid.vao);
        glDrawArrays(fallback_grid.primitive, 0, fallback_grid.count);
    }
};

Terrain::Terrain(const std::filesystem::path& asset_dir,
                 const TerrainManifest& manifest)
    : impl_(std::make_unique<Impl>(asset_dir, manifest)) {}

Terrain::~Terrain() = default;

void Terrain::draw(const glm::mat4& view, const glm::mat4& projection,
                   bool realistic, unsigned int shadow_texture,
                   const glm::mat4& light_view_projection,
                   bool shadows_enabled, const SkyManifest& sky,
                   const LightingManifest& lighting) const {
    if (!realistic || impl_->fallback) {
        impl_->draw_fallback(view, projection);
        return;
    }

    // Draw the frame first; its center hole prevents any coplanar overlap with
    // the displaced terrain itself.
    const bool legacy = impl_->quality == QualityPreset::low;
    impl_->draw_solid(impl_->frame, view, projection,
                      legacy
                          ? std::array<float, 3>{79.0F / 255.0F,
                                                 90.0F / 255.0F,
                                                 58.0F / 255.0F}
                          : std::array<float, 3>{0.19F, 0.23F, 0.15F});
    impl_->terrain_program.use();
    glUniformMatrix4fv(impl_->terrain_program.uniform("uView"), 1, GL_FALSE,
                       glm::value_ptr(view));
    glUniformMatrix4fv(impl_->terrain_program.uniform("uProjection"), 1, GL_FALSE,
                       glm::value_ptr(projection));
    glUniformMatrix4fv(
        impl_->terrain_program.uniform("uLightViewProjection"), 1, GL_FALSE,
        glm::value_ptr(light_view_projection));
    glUniform1f(impl_->terrain_program.uniform("uMaxHeight"), impl_->max_height);
    glUniform1f(impl_->terrain_program.uniform("uAlbedoRepeat"),
                impl_->albedo_repeat);
    glUniform1i(impl_->terrain_program.uniform("uHeightmap"), 0);
    glUniform1i(impl_->terrain_program.uniform("uAlbedo"), 1);
    glUniform1i(impl_->terrain_program.uniform("uNormalMap"), 2);
    glUniform1i(impl_->terrain_program.uniform("uShadowMap"), 7);
    glUniform1i(impl_->terrain_program.uniform("uShadowsEnabled"),
                shadows_enabled ? 1 : 0);
    const auto sun_direction = environment_sun_direction(sky);
    glUniform3fv(impl_->terrain_program.uniform("uSunDirection"), 1,
                 sun_direction.data());
    glUniform3fv(impl_->terrain_program.uniform("uSunColor"), 1,
                 lighting.sun_color.data());
    glUniform1f(impl_->terrain_program.uniform("uSunIntensity"),
                lighting.sun_intensity);
    glUniform3fv(impl_->terrain_program.uniform("uAmbientColor"), 1,
                 lighting.ambient_color.data());
    glUniform1f(impl_->terrain_program.uniform("uAmbientIntensity"),
                lighting.ambient_intensity);
    const QualitySettings quality = quality_settings(impl_->quality);
    const glm::mat4 inverse_view = glm::inverse(view);
    const glm::vec3 camera_position = glm::vec3{inverse_view[3]};
    glUniform3fv(impl_->terrain_program.uniform("uCameraPosition"), 1,
                 glm::value_ptr(camera_position));
    glUniform3fv(impl_->terrain_program.uniform("uFogColor"), 1,
                 lighting.fog_color.data());
    glUniform1f(impl_->terrain_program.uniform("uFogDensity"),
                std::max(lighting.fog_density, quality.fog_density));
    glUniform1f(impl_->terrain_program.uniform("uAmbientBoost"),
                quality.ambient_boost);
    glUniform1i(impl_->terrain_program.uniform("uArtQuality"), quality.art_level);
    glUniform1i(impl_->terrain_program.uniform("uShadowKernelRadius"),
                quality.shadow_kernel_radius);
    glBindTextureUnit(0, impl_->height_texture);
    glBindTextureUnit(1, impl_->albedo_texture);
    glBindTextureUnit(2, impl_->normal_texture);
    glBindTextureUnit(7, shadow_texture);
    glBindVertexArray(impl_->terrain.vao);
    glDrawElements(GL_TRIANGLES, impl_->terrain.count, GL_UNSIGNED_INT, nullptr);
}

bool Terrain::using_fallback() const noexcept { return impl_->fallback; }

float Terrain::height_at(float x, float y) const noexcept {
    return impl_->height_at(x, y);
}

void Terrain::set_albedo_repeat(float repeat) noexcept {
    impl_->albedo_repeat = std::max(repeat, 0.001F);
}

void Terrain::set_quality(QualityPreset quality) noexcept {
    impl_->set_quality(quality);
}

}  // namespace drone::render
