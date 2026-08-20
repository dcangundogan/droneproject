#include "render/drone_renderer.hpp"

#include "render/assets/manifests.hpp"
#include "render/drone_mesh.hpp"
#include "render/gl/shader.hpp"
#include "render/instances.hpp"
#include "render/sky.hpp"
#include "render/selection_marker.hpp"
#include "render/selection_state.hpp"
#ifdef DRONE_HAS_CUDA
#include "render/cuda/instance_packer.hpp"
#include "render/cuda/selection_packer.hpp"
#endif

#include <glad/gl.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string_view>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace drone::render {
namespace {

constexpr int shadow_size = 1024;

constexpr std::string_view body_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aBaseColor;
layout(location = 3) in vec3 iPosition;
layout(location = 4) in float iYaw;
layout(location = 5) in vec4 iTint;
layout(location = 6) in float aMetallic;
layout(location = 7) in float aRoughness;

uniform mat4 uView;
uniform mat4 uProjection;
uniform mat4 uLightViewProjection;

out vec3 vNormal;
out vec3 vWorldPosition;
out vec4 vBaseColor;
out vec4 vTint;
out vec2 vMaterial;
out vec4 vLightPosition;

void emitVertex(vec3 localPosition, vec3 localNormal) {
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    vec3 world = yaw * localPosition + iPosition;
    vNormal = normalize(yaw * localNormal);
    vWorldPosition = world;
    vBaseColor = aBaseColor;
    vTint = iTint;
    vMaterial = vec2(aMetallic, aRoughness);
    vLightPosition = uLightViewProjection * vec4(world, 1.0);
    gl_Position = uProjection * uView * vec4(world, 1.0);
}

void main() { emitVertex(aPosition, aNormal); }
)glsl";

constexpr std::string_view rotor_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aBaseColor;
layout(location = 3) in vec3 iPosition;
layout(location = 4) in float iYaw;
layout(location = 5) in vec4 iTint;
layout(location = 6) in float aMetallic;
layout(location = 7) in float aRoughness;
layout(location = 8) in vec3 aRotorOffset;
layout(location = 9) in float aSpinDirection;

uniform mat4 uView;
uniform mat4 uProjection;
uniform mat4 uLightViewProjection;
uniform float uTimeSeconds;

out vec3 vNormal;
out vec3 vWorldPosition;
out vec4 vBaseColor;
out vec4 vTint;
out vec2 vMaterial;
out vec4 vLightPosition;

void main() {
    // Rotors.tsx uses 60 RPM and alternating +/- direction. The source's
    // local Y axis becomes native Z after gltf_basis(), hence rotate in XY.
    float angle = uTimeSeconds * 6.28318530718 * aSpinDirection;
    float rc = cos(angle);
    float rs = sin(angle);
    mat3 spin = mat3(rc, rs, 0.0, -rs, rc, 0.0, 0.0, 0.0, 1.0);
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    vec3 world = yaw * (spin * aPosition + aRotorOffset) + iPosition;
    vNormal = normalize(yaw * spin * aNormal);
    vWorldPosition = world;
    vBaseColor = aBaseColor;
    vTint = iTint;
    vMaterial = vec2(aMetallic, aRoughness);
    vLightPosition = uLightViewProjection * vec4(world, 1.0);
    gl_Position = uProjection * uView * vec4(world, 1.0);
}
)glsl";

constexpr std::string_view surface_fragment_shader = R"glsl(#version 450 core
in vec3 vNormal;
in vec3 vWorldPosition;
in vec4 vBaseColor;
in vec4 vTint;
in vec2 vMaterial;
in vec4 vLightPosition;
layout(location = 0) out vec4 outColor;

uniform vec3 uCameraPosition;
uniform vec3 uIrradiance[9];
uniform float uEnvironmentIntensity;
uniform sampler2DShadow uShadowMap;
uniform bool uShadowsEnabled;
uniform vec3 uSunDirection;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uAmbientColor;
uniform float uAmbientIntensity;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform float uAmbientBoost;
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

vec3 shIrradiance(vec3 n) {
    float basis[9] = float[](
        0.282094792, 0.488602512*n.y, 0.488602512*n.z,
        0.488602512*n.x, 1.092548431*n.x*n.y,
        1.092548431*n.y*n.z, 0.315391565*(3.0*n.z*n.z-1.0),
        1.092548431*n.x*n.z, 0.546274215*(n.x*n.x-n.y*n.y));
    vec3 result = vec3(0.0);
    for (int i = 0; i < 9; ++i) result += uIrradiance[i] * basis[i];
    return max(result, vec3(0.0));
}

float shadowVisibility(vec3 normal, vec3 sun) {
    if (!uShadowsEnabled) return 1.0;
    vec3 projected = vLightPosition.xyz / vLightPosition.w;
    projected = projected * 0.5 + 0.5;
    if (projected.z <= 0.0 || projected.z >= 1.0) return 1.0;
    float bias = max(0.0005 * (1.0 - dot(normal, sun)), 0.0001);
    vec2 texel = 1.0 / vec2(textureSize(uShadowMap, 0));
    float visibility = 0.0;
    if (uShadowKernelRadius <= 1) {
        for (int y = -1; y <= 1; ++y) {
            for (int x = -1; x <= 1; ++x) {
                visibility += texture(
                    uShadowMap,
                    vec3(projected.xy + vec2(x, y) * texel,
                         projected.z - bias));
            }
        }
        return visibility / 9.0;
    }
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            visibility += texture(
                uShadowMap,
                vec3(projected.xy + vec2(x, y) * texel,
                     projected.z - bias));
        }
    }
    return visibility / 25.0;
}

void main() {
    vec3 normal = normalize(vNormal);
    vec3 sun = normalize(uSunDirection);
    vec3 viewDirection = normalize(uCameraPosition - vWorldPosition);
    vec3 halfDirection = normalize(sun + viewDirection);
    float roughness = clamp(vMaterial.y, 0.04, 1.0);
    float metallic = clamp(vMaterial.x, 0.0, 1.0);
    float direct = max(dot(normal, sun), 0.0) * shadowVisibility(normal, sun);
    float specular = pow(max(dot(normal, halfDirection), 0.0),
                         mix(128.0, 4.0, roughness));
    vec3 albedo = vBaseColor.rgb * vTint.rgb;
    vec3 environment = shIrradiance(normal) * uEnvironmentIntensity;
    vec3 directLight = uSunColor * uSunIntensity * direct;
    float ambientBoost = uArtQuality == 0 ? 1.0 : uAmbientBoost;
    vec3 light = albedo *
        (uAmbientColor * uAmbientIntensity * ambientBoost + directLight + environment) +
        mix(vec3(0.04), albedo, metallic) * specular * directLight;
    vec3 mapped = neutralToneMap(light);
    if (uArtQuality > 0) {
        float distanceToCamera = length(uCameraPosition - vWorldPosition);
        float fog = 1.0 - exp(-uFogDensity * distanceToCamera);
        mapped = mix(mapped, uFogColor, clamp(fog, 0.0, 0.94));
    }
    outColor = vec4(pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2)),
                    vBaseColor.a);
}
)glsl";

constexpr std::string_view shadow_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 3) in vec3 iPosition;
layout(location = 4) in float iYaw;
uniform mat4 uLightViewProjection;
void main() {
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    gl_Position = uLightViewProjection * vec4(yaw * aPosition + iPosition, 1.0);
}
)glsl";

constexpr std::string_view shadow_fragment_shader = R"glsl(#version 450 core
void main() {}
)glsl";

constexpr std::string_view billboard_vertex_shader = R"glsl(#version 450 core
layout(location = 3) in vec3 iPosition;
layout(location = 5) in vec4 iTint;
uniform mat4 uView;
uniform mat4 uProjection;
out vec4 vTint;
void main() {
    vec4 viewPosition = uView * vec4(iPosition, 1.0);
    gl_Position = uProjection * viewPosition;
    gl_PointSize = clamp(260.0 / max(-viewPosition.z, 1.0), 3.0, 9.0);
    vTint = iTint;
}
)glsl";

constexpr std::string_view billboard_fragment_shader = R"glsl(#version 450 core
in vec4 vTint;
layout(location = 0) out vec4 outColor;
void main() {
    vec2 delta = gl_PointCoord * 2.0 - 1.0;
    float radius = length(delta);
    if (radius > 1.0) discard;
    float coverage = 1.0 - smoothstep(0.82, 1.0, radius);
    outColor = vec4(vTint.rgb * vec3(0.35, 0.42, 0.48), coverage);
}
)glsl";

constexpr std::string_view selection_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 3) in vec3 iPosition;
layout(location = 5) in vec4 iTint;
uniform mat4 uView;
uniform mat4 uProjection;
uniform vec2 uViewport;
out vec4 vTint;
void main() {
    vec4 center = uProjection * uView * vec4(iPosition, 1.0);
    vec2 pixelOffset = aPosition.xy * 12.0;
    center.xy += pixelOffset * (2.0 / uViewport) * center.w;
    gl_Position = center;
    vTint = iTint;
}
)glsl";

constexpr std::string_view selection_fragment_shader = R"glsl(#version 450 core
in vec4 vTint;
layout(location = 0) out vec4 outColor;
void main() {
    outColor = vec4(vTint.rgb, 0.92);
}
)glsl";

[[nodiscard]] GLsizei checked_count(std::size_t count, const char* label) {
    if (count > static_cast<std::size_t>(std::numeric_limits<GLsizei>::max())) {
        throw std::runtime_error(std::string{label} + " exceeds OpenGL count range");
    }
    return static_cast<GLsizei>(count);
}

void configure_instances(GLuint vao) {
    glEnableVertexArrayAttrib(vao, 3);
    glVertexArrayAttribFormat(vao, 3, 3, GL_FLOAT, GL_FALSE,
                              static_cast<GLuint>(offsetof(Instance, pos)));
    glVertexArrayAttribBinding(vao, 3, 1);
    glEnableVertexArrayAttrib(vao, 4);
    glVertexArrayAttribFormat(vao, 4, 1, GL_FLOAT, GL_FALSE,
                              static_cast<GLuint>(offsetof(Instance, yaw)));
    glVertexArrayAttribBinding(vao, 4, 1);
    glEnableVertexArrayAttrib(vao, 5);
    glVertexArrayAttribFormat(vao, 5, 4, GL_UNSIGNED_BYTE, GL_TRUE,
                              static_cast<GLuint>(offsetof(Instance, rgba)));
    glVertexArrayAttribBinding(vao, 5, 1);
    glVertexArrayBindingDivisor(vao, 1, 1);
}

struct GpuMesh {
    GLuint vao = 0;
    GLuint vertex_buffer = 0;
    GLuint index_buffer = 0;
    GLsizei index_count = 0;

    ~GpuMesh() {
        if (index_buffer != 0) glDeleteBuffers(1, &index_buffer);
        if (vertex_buffer != 0) glDeleteBuffers(1, &vertex_buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }
    GpuMesh() = default;
    GpuMesh(const GpuMesh&) = delete;
    GpuMesh& operator=(const GpuMesh&) = delete;

    void create(const DroneBodyMesh& mesh) {
        index_count = checked_count(mesh.indices.size(), "drone index count");
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vertex_buffer);
        glCreateBuffers(1, &index_buffer);
        glNamedBufferStorage(vertex_buffer,
            static_cast<GLsizeiptr>(mesh.vertices.size() * sizeof(DroneSurfaceVertex)),
            mesh.vertices.data(), 0);
        glNamedBufferStorage(index_buffer,
            static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(std::uint32_t)),
            mesh.indices.data(), 0);
        glVertexArrayVertexBuffer(vao, 0, vertex_buffer, 0, sizeof(DroneSurfaceVertex));
        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneSurfaceVertex, position)));
        glVertexArrayAttribBinding(vao, 0, 0);
        glEnableVertexArrayAttrib(vao, 1);
        glVertexArrayAttribFormat(vao, 1, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneSurfaceVertex, normal)));
        glVertexArrayAttribBinding(vao, 1, 0);
        glEnableVertexArrayAttrib(vao, 2);
        glVertexArrayAttribFormat(vao, 2, 4, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneSurfaceVertex, base_color)));
        glVertexArrayAttribBinding(vao, 2, 0);
        glEnableVertexArrayAttrib(vao, 6);
        glVertexArrayAttribFormat(vao, 6, 1, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneSurfaceVertex, metallic)));
        glVertexArrayAttribBinding(vao, 6, 0);
        glEnableVertexArrayAttrib(vao, 7);
        glVertexArrayAttribFormat(vao, 7, 1, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneSurfaceVertex, roughness)));
        glVertexArrayAttribBinding(vao, 7, 0);
        glVertexArrayElementBuffer(vao, index_buffer);
        configure_instances(vao);
    }
};

struct GpuRotorMesh : GpuMesh {
    void create_rotors(const DroneRotorMesh& mesh) {
        index_count = checked_count(mesh.indices.size(), "rotor index count");
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vertex_buffer);
        glCreateBuffers(1, &index_buffer);
        glNamedBufferStorage(vertex_buffer,
            static_cast<GLsizeiptr>(mesh.vertices.size() * sizeof(DroneRotorVertex)),
            mesh.vertices.data(), 0);
        glNamedBufferStorage(index_buffer,
            static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(std::uint32_t)),
            mesh.indices.data(), 0);
        glVertexArrayVertexBuffer(vao, 0, vertex_buffer, 0, sizeof(DroneRotorVertex));
        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, surface) +
                                offsetof(DroneSurfaceVertex, position)));
        glVertexArrayAttribBinding(vao, 0, 0);
        glEnableVertexArrayAttrib(vao, 1);
        glVertexArrayAttribFormat(vao, 1, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, surface) +
                                offsetof(DroneSurfaceVertex, normal)));
        glVertexArrayAttribBinding(vao, 1, 0);
        glEnableVertexArrayAttrib(vao, 2);
        glVertexArrayAttribFormat(vao, 2, 4, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, surface) +
                                offsetof(DroneSurfaceVertex, base_color)));
        glVertexArrayAttribBinding(vao, 2, 0);
        glEnableVertexArrayAttrib(vao, 6);
        glVertexArrayAttribFormat(vao, 6, 1, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, surface) +
                                offsetof(DroneSurfaceVertex, metallic)));
        glVertexArrayAttribBinding(vao, 6, 0);
        glEnableVertexArrayAttrib(vao, 7);
        glVertexArrayAttribFormat(vao, 7, 1, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, surface) +
                                offsetof(DroneSurfaceVertex, roughness)));
        glVertexArrayAttribBinding(vao, 7, 0);
        glEnableVertexArrayAttrib(vao, 8);
        glVertexArrayAttribFormat(vao, 8, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, local_offset)));
        glVertexArrayAttribBinding(vao, 8, 0);
        glEnableVertexArrayAttrib(vao, 9);
        glVertexArrayAttribFormat(vao, 9, 1, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(DroneRotorVertex, spin_direction)));
        glVertexArrayAttribBinding(vao, 9, 0);
        glVertexArrayElementBuffer(vao, index_buffer);
        configure_instances(vao);
    }
};

struct SelectionRingMesh {
    GLuint vao = 0;
    GLuint vertex_buffer = 0;
    GLsizei vertex_count = 0;

    SelectionRingMesh() {
        constexpr int segments = 64;
        constexpr float outer_radius = 1.8F;
        constexpr float inner_radius = 1.35F;
        std::array<glm::vec3, (segments + 1) * 2> vertices{};
        for (int segment = 0; segment <= segments; ++segment) {
            const float angle = glm::two_pi<float>() *
                static_cast<float>(segment) / static_cast<float>(segments);
            const glm::vec3 direction{std::cos(angle), std::sin(angle), 0.0F};
            vertices[static_cast<std::size_t>(segment) * 2] =
                direction * outer_radius;
            vertices[static_cast<std::size_t>(segment) * 2 + 1] =
                direction * inner_radius;
        }
        vertex_count = static_cast<GLsizei>(vertices.size());
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vertex_buffer);
        glNamedBufferStorage(
            vertex_buffer, static_cast<GLsizeiptr>(sizeof(vertices)),
            vertices.data(), 0);
        glVertexArrayVertexBuffer(vao, 0, vertex_buffer, 0, sizeof(glm::vec3));
        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(vao, 0, 0);
        configure_instances(vao);
    }

    ~SelectionRingMesh() {
        if (vertex_buffer != 0) glDeleteBuffers(1, &vertex_buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }
};

void bind_instances(GLuint vao, const InstanceBuffer& instances) {
    glVertexArrayVertexBuffer(
        vao, 1, instances.buffer(),
        static_cast<GLintptr>(instances.slot_offset_bytes()), sizeof(Instance));
}

void draw_mesh(const GpuMesh& mesh, const InstanceBuffer& instances) {
    if (instances.count() == 0 || mesh.index_count == 0) return;
    bind_instances(mesh.vao, instances);
    glBindVertexArray(mesh.vao);
    glDrawElementsInstanced(
        GL_TRIANGLES, mesh.index_count, GL_UNSIGNED_INT, nullptr,
        checked_count(instances.count(), "drone instance count"));
}

#ifdef DRONE_HAS_CUDA
void draw_mesh_indirect(
    const GpuMesh& mesh, const InstanceBuffer& instances,
    GLuint indirect_buffer, std::size_t command_offset) {
    bind_instances(mesh.vao, instances);
    glBindVertexArray(mesh.vao);
    glBindBuffer(GL_DRAW_INDIRECT_BUFFER, indirect_buffer);
    glDrawElementsIndirect(
        GL_TRIANGLES, GL_UNSIGNED_INT,
        reinterpret_cast<const void*>(command_offset));
}
#endif

}  // namespace

struct DroneRenderer::Impl {
    DroneLodConfig lod_config;
    DronePacker packer{lod_config};
    InstanceBuffer l0_instances;
    InstanceBuffer l1_instances;
    InstanceBuffer l2_instances;
    InstanceBuffer selection_instances;
    PackedDroneCounts packed;
    GpuMesh l0_mesh;
    GpuMesh l1_mesh;
    GpuRotorMesh rotor_mesh;
    ShaderProgram body_program{body_vertex_shader, surface_fragment_shader};
    ShaderProgram rotor_program{rotor_vertex_shader, surface_fragment_shader};
    ShaderProgram shadow_program{shadow_vertex_shader, shadow_fragment_shader};
    ShaderProgram billboard_program{billboard_vertex_shader, billboard_fragment_shader};
    ShaderProgram selection_program{selection_vertex_shader, selection_fragment_shader};
    SelectionRingMesh selection_ring;
    GLuint billboard_vao = 0;
    GLuint shadow_texture = 0;
    GLuint shadow_framebuffer = 0;
    GLuint cuda_count_buffer = 0;
    bool device_packed = false;
#ifdef DRONE_HAS_CUDA
    std::unique_ptr<CudaInstancePacker> cuda_packer;
    std::unique_ptr<CudaSelectionPacker> cuda_selection_packer;
    std::size_t cuda_capacity = 0;
    std::size_t cuda_selection_capacity = 0;
    unsigned int cuda_tactical_map_buffer = 0;
    std::size_t cuda_tactical_map_capacity = 0;
#endif
    glm::mat4 light_view_projection{1.0F};

    explicit Impl(const std::filesystem::path& asset_dir) {
        const DroneManifest manifest = parse_drone_manifest(
            read_text_file(asset_dir / "drones/manifest.json"));
        const auto model_entry = manifest.models.find(manifest.active);
        if (model_entry == manifest.models.end()) {
            throw std::runtime_error("active drone model is absent from manifest");
        }
        const DroneModelEntry& entry = model_entry->second;
        const auto rotor_names = parse_rotor_indices(
            read_text_file(asset_dir / "drones" / entry.rotor_indices));
        const LoadedModel model = load_model(
            asset_dir / "drones" / entry.gltf, rotor_names, {});
        const DroneBodyMesh l0 = build_drone_body(model, entry.scale);
        const DroneBodyMesh l1 = build_drone_body(model, entry.scale, 4);
        const DroneRotorMesh rotors = build_drone_rotors(model, entry.scale);
        if (l0.indices.empty() || l1.indices.empty() || rotors.indices.empty()) {
            throw std::runtime_error("active drone model has incomplete R2 geometry");
        }
        l0_mesh.create(l0);
        l1_mesh.create(l1);
        rotor_mesh.create_rotors(rotors);

        glCreateVertexArrays(1, &billboard_vao);
        configure_instances(billboard_vao);
        glCreateBuffers(1, &cuda_count_buffer);
#ifdef DRONE_HAS_CUDA
        glNamedBufferStorage(cuda_count_buffer, CudaDrawLayout::bytes, nullptr,
                             GL_DYNAMIC_STORAGE_BIT);
#else
        glNamedBufferStorage(cuda_count_buffer, 4 * sizeof(std::uint32_t), nullptr,
                             GL_DYNAMIC_STORAGE_BIT);
#endif

        glCreateTextures(GL_TEXTURE_2D, 1, &shadow_texture);
        glTextureStorage2D(shadow_texture, 1, GL_DEPTH_COMPONENT24,
                           shadow_size, shadow_size);
        glTextureParameteri(shadow_texture, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(shadow_texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(shadow_texture, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
        glTextureParameteri(shadow_texture, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
        glTextureParameteri(shadow_texture, GL_TEXTURE_COMPARE_MODE,
                            GL_COMPARE_REF_TO_TEXTURE);
        glTextureParameteri(shadow_texture, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        constexpr float border[] = {1.0F, 1.0F, 1.0F, 1.0F};
        glTextureParameterfv(shadow_texture, GL_TEXTURE_BORDER_COLOR, border);
        glCreateFramebuffers(1, &shadow_framebuffer);
        glNamedFramebufferTexture(
            shadow_framebuffer, GL_DEPTH_ATTACHMENT, shadow_texture, 0);
        glNamedFramebufferDrawBuffer(shadow_framebuffer, GL_NONE);
        glNamedFramebufferReadBuffer(shadow_framebuffer, GL_NONE);
        if (glCheckNamedFramebufferStatus(shadow_framebuffer, GL_FRAMEBUFFER) !=
            GL_FRAMEBUFFER_COMPLETE) {
            throw std::runtime_error("could not create R2 shadow framebuffer");
        }

        // SceneRoot.tsx parity: sun (120,80,200), one 1024 near cascade,
        // orthographic +/-120, near 1, far 500.
        const glm::mat4 light_view = glm::lookAt(
            glm::vec3{120.0F, 80.0F, 200.0F}, glm::vec3{0.0F},
            glm::vec3{0.0F, 0.0F, 1.0F});
        light_view_projection = glm::ortho(
            -120.0F, 120.0F, -120.0F, 120.0F, 1.0F, 500.0F) * light_view;
    }

    ~Impl() {
#ifdef DRONE_HAS_CUDA
        cuda_selection_packer.reset();
        cuda_packer.reset();
#endif
        if (cuda_count_buffer != 0) glDeleteBuffers(1, &cuda_count_buffer);
        if (shadow_framebuffer != 0) glDeleteFramebuffers(1, &shadow_framebuffer);
        if (shadow_texture != 0) glDeleteTextures(1, &shadow_texture);
        if (billboard_vao != 0) glDeleteVertexArrays(1, &billboard_vao);
    }

    void set_capacity(std::size_t capacity) {
        packer.reset(capacity);
        l0_instances.reset(capacity);
        l1_instances.reset(capacity);
        l2_instances.reset(capacity);
    }

    PackedDroneCounts pack_frame(
        const FrameView& frame, const glm::mat4& view_projection,
        glm::vec3 camera_position, bool realistic) {
        set_capacity(frame.count);
        auto l0 = l0_instances.begin_write();
        auto l1 = l1_instances.begin_write();
        auto l2 = l2_instances.begin_write();
        packed = packer.pack(
            frame, view_projection, camera_position, realistic, l0, l1, l2);
        l0_instances.end_write(packed.l0);
        l1_instances.end_write(packed.l1);
        l2_instances.end_write(packed.l2);
        device_packed = false;
        return packed;
    }

    void pack_selection_frame(
        const FrameView& frame, const SelectionState& selection) {
#ifdef DRONE_HAS_CUDA
        if (cuda_selection_packer != nullptr) {
            cuda_selection_packer->release();
            cuda_selection_capacity = 0;
        }
#endif
        if (selection.empty()) {
            selection_instances.publish_device_count(0);
            return;
        }
        selection_instances.reset(selection.indices().size());
        auto output = selection_instances.begin_write();
        const std::size_t count = pack_selection_markers(selection, frame, output);
        selection_instances.end_write(count);
    }

#ifdef DRONE_HAS_CUDA
    PackedDroneCounts pack_device(
        DeviceSwarmView state, const glm::mat4& view_projection,
        glm::vec3 camera_position, bool realistic,
        bool update_tactical_map) {
        if (cuda_packer == nullptr) {
            cuda_packer = std::make_unique<CudaInstancePacker>();
        }
        if (state.count > cuda_capacity) {
            cuda_packer->release();
            l0_instances.reset_device(state.count);
            l1_instances.reset_device(state.count);
            l2_instances.reset_device(state.count);
            cuda_packer->reset(
                l0_instances.buffer(), l1_instances.buffer(), l2_instances.buffer(),
                cuda_count_buffer, state.count, cuda_tactical_map_buffer);
            cuda_capacity = state.count;
        }
        static_cast<void>(cuda_packer->pack(
            state, glm::value_ptr(view_projection), glm::value_ptr(camera_position),
            realistic, lod_config, static_cast<unsigned int>(l0_mesh.index_count),
            static_cast<unsigned int>(l1_mesh.index_count),
            static_cast<unsigned int>(rotor_mesh.index_count),
            update_tactical_map));
        packed = {};
        device_packed = true;
        return packed;
    }

    void set_tactical_map_buffer(unsigned int buffer, std::size_t capacity) {
        if (buffer == cuda_tactical_map_buffer &&
            capacity == cuda_tactical_map_capacity) {
            return;
        }
        if (cuda_packer != nullptr) cuda_packer->release();
        cuda_capacity = 0;
        cuda_tactical_map_buffer = buffer;
        cuda_tactical_map_capacity = capacity;
    }

    void pack_selection_device_frame(
        DeviceSwarmView state, const SelectionState& selection) {
        if (selection.empty()) {
            selection_instances.publish_device_count(0);
            return;
        }
        if (cuda_selection_packer == nullptr) {
            cuda_selection_packer = std::make_unique<CudaSelectionPacker>();
        }
        if (selection.indices().size() > cuda_selection_capacity) {
            cuda_selection_packer->release();
            selection_instances.reset_device(selection.indices().size());
            cuda_selection_packer->reset(
                selection_instances.buffer(), selection.indices().size());
            cuda_selection_capacity = selection.indices().size();
        }
        cuda_selection_packer->pack(
            state, selection.indices(), selection.revision());
        selection_instances.publish_device_count(selection.indices().size());
    }
#endif

    void shadow(bool enabled) {
        if (!enabled || (!device_packed && packed.l0 == 0 && packed.l1 == 0)) return;
        glBindFramebuffer(GL_FRAMEBUFFER, shadow_framebuffer);
        glViewport(0, 0, shadow_size, shadow_size);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.5F, 2.0F);
        shadow_program.use();
        glUniformMatrix4fv(shadow_program.uniform("uLightViewProjection"),
                           1, GL_FALSE, glm::value_ptr(light_view_projection));
        // Near L0 bodies cast with L1 geometry; rotors are intentionally absent.
#ifdef DRONE_HAS_CUDA
        if (device_packed) {
            draw_mesh_indirect(l1_mesh, l0_instances, cuda_count_buffer,
                               CudaDrawLayout::l0_shadow);
            draw_mesh_indirect(l1_mesh, l1_instances, cuda_count_buffer,
                               CudaDrawLayout::l1_shadow);
        } else
#endif
        {
            draw_mesh(l1_mesh, l0_instances);
            draw_mesh(l1_mesh, l1_instances);
        }
        glDisable(GL_POLYGON_OFFSET_FILL);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void set_sun_direction(const SkyManifest& sky) {
        const auto direction_values = environment_sun_direction(sky);
        const glm::vec3 direction{
            direction_values[0], direction_values[1], direction_values[2]};
        const glm::vec3 up = std::abs(direction.z) > 0.98F
            ? glm::vec3{0.0F, 1.0F, 0.0F}
            : glm::vec3{0.0F, 0.0F, 1.0F};
        const glm::mat4 light_view = glm::lookAt(
            direction * 250.0F, glm::vec3{0.0F}, up);
        light_view_projection = glm::ortho(
            -120.0F, 120.0F, -120.0F, 120.0F, 1.0F, 500.0F) * light_view;
    }

    void set_surface_uniforms(
        ShaderProgram& program, const glm::mat4& view,
        const glm::mat4& projection, const Sky& sky,
        bool shadows_enabled, const SkyManifest& sky_manifest,
        const LightingManifest& lighting,
        QualityPreset quality_preset) const {
        glUniformMatrix4fv(program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glUniformMatrix4fv(program.uniform("uLightViewProjection"), 1, GL_FALSE,
                           glm::value_ptr(light_view_projection));
        const glm::mat4 inverse_view = glm::inverse(view);
        const glm::vec3 camera_position = glm::vec3{inverse_view[3]};
        glUniform3fv(program.uniform("uCameraPosition"), 1,
                     glm::value_ptr(camera_position));
        glUniform3fv(program.uniform("uIrradiance[0]"), 9,
                     glm::value_ptr(sky.irradiance()[0]));
        glUniform1f(program.uniform("uEnvironmentIntensity"), sky.intensity());
        glUniform1i(program.uniform("uShadowMap"), 7);
        glUniform1i(program.uniform("uShadowsEnabled"), shadows_enabled ? 1 : 0);
        const auto sun_direction = environment_sun_direction(sky_manifest);
        glUniform3fv(program.uniform("uSunDirection"), 1, sun_direction.data());
        glUniform3fv(program.uniform("uSunColor"), 1, lighting.sun_color.data());
        glUniform1f(program.uniform("uSunIntensity"), lighting.sun_intensity);
        glUniform3fv(program.uniform("uAmbientColor"), 1,
                     lighting.ambient_color.data());
        glUniform1f(program.uniform("uAmbientIntensity"),
                    lighting.ambient_intensity);
        const QualitySettings quality = quality_settings(quality_preset);
        glUniform3fv(program.uniform("uFogColor"), 1,
                     lighting.fog_color.data());
        glUniform1f(program.uniform("uFogDensity"),
                    std::max(lighting.fog_density, quality.fog_density));
        glUniform1f(program.uniform("uAmbientBoost"), quality.ambient_boost);
        glUniform1i(program.uniform("uArtQuality"), quality.art_level);
        glUniform1i(program.uniform("uShadowKernelRadius"),
                    quality.shadow_kernel_radius);
        glBindTextureUnit(7, shadow_texture);
    }

    void opaque(
        const glm::mat4& view, const glm::mat4& projection,
        const Sky& sky, float time_seconds, bool shadows_enabled,
        const SkyManifest& sky_manifest, const LightingManifest& lighting,
        QualityPreset quality) {
        body_program.use();
        set_surface_uniforms(body_program, view, projection, sky, shadows_enabled,
                             sky_manifest, lighting, quality);
#ifdef DRONE_HAS_CUDA
        if (device_packed) {
            draw_mesh_indirect(l0_mesh, l0_instances, cuda_count_buffer,
                               CudaDrawLayout::l0_body);
            draw_mesh_indirect(l1_mesh, l1_instances, cuda_count_buffer,
                               CudaDrawLayout::l1_body);
        } else
#endif
        {
            draw_mesh(l0_mesh, l0_instances);
            draw_mesh(l1_mesh, l1_instances);
        }

        if (device_packed || l0_instances.count() != 0) {
            rotor_program.use();
            set_surface_uniforms(rotor_program, view, projection, sky, shadows_enabled,
                                 sky_manifest, lighting, quality);
            glUniform1f(rotor_program.uniform("uTimeSeconds"), time_seconds);
#ifdef DRONE_HAS_CUDA
            if (device_packed) {
                draw_mesh_indirect(rotor_mesh, l0_instances, cuda_count_buffer,
                                   CudaDrawLayout::rotors);
            } else
#endif
            {
                draw_mesh(rotor_mesh, l0_instances);
            }
        }

        if (device_packed || l2_instances.count() != 0) {
            billboard_program.use();
            glUniformMatrix4fv(billboard_program.uniform("uView"), 1, GL_FALSE,
                               glm::value_ptr(view));
            glUniformMatrix4fv(billboard_program.uniform("uProjection"), 1, GL_FALSE,
                               glm::value_ptr(projection));
            bind_instances(billboard_vao, l2_instances);
            glBindVertexArray(billboard_vao);
            glEnable(GL_PROGRAM_POINT_SIZE);
            glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
#ifdef DRONE_HAS_CUDA
            if (device_packed) {
                glBindBuffer(GL_DRAW_INDIRECT_BUFFER, cuda_count_buffer);
                glDrawArraysIndirect(
                    GL_POINTS,
                    reinterpret_cast<const void*>(CudaDrawLayout::billboards));
            } else
#endif
            {
                glDrawArraysInstanced(
                    GL_POINTS, 0, 1,
                    checked_count(l2_instances.count(), "billboard instance count"));
            }
            glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
        }

        l0_instances.mark_draw_complete();
        l1_instances.mark_draw_complete();
        l2_instances.mark_draw_complete();
    }

    void selection(const glm::mat4& view, const glm::mat4& projection,
                   int viewport_width, int viewport_height) {
        if (selection_instances.count() == 0) return;
        selection_program.use();
        glUniformMatrix4fv(selection_program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(selection_program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glUniform2f(selection_program.uniform("uViewport"),
                    static_cast<float>(viewport_width),
                    static_cast<float>(viewport_height));
        bind_instances(selection_ring.vao, selection_instances);
        glBindVertexArray(selection_ring.vao);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDrawArraysInstanced(
            GL_TRIANGLE_STRIP, 0, selection_ring.vertex_count,
            checked_count(selection_instances.count(), "selection marker count"));
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        selection_instances.mark_draw_complete();
    }
};

DroneRenderer::DroneRenderer(const std::filesystem::path& asset_dir)
    : impl_(std::make_unique<Impl>(asset_dir)) {}
DroneRenderer::~DroneRenderer() = default;
void DroneRenderer::reset(std::size_t capacity) { impl_->set_capacity(capacity); }
PackedDroneCounts DroneRenderer::pack(
    const FrameView& frame, const glm::mat4& view_projection,
    glm::vec3 camera_position, bool realistic) {
    return impl_->pack_frame(frame, view_projection, camera_position, realistic);
}

void DroneRenderer::pack_selection(
    const FrameView& frame, const SelectionState& selection) {
    impl_->pack_selection_frame(frame, selection);
}
#ifdef DRONE_HAS_CUDA
void DroneRenderer::set_tactical_map_buffer(
    unsigned int buffer, std::size_t capacity) {
    impl_->set_tactical_map_buffer(buffer, capacity);
}
PackedDroneCounts DroneRenderer::pack_device(
    DeviceSwarmView state, const glm::mat4& view_projection,
    glm::vec3 camera_position, bool realistic, bool update_tactical_map) {
    return impl_->pack_device(
        state, view_projection, camera_position, realistic,
        update_tactical_map);
}

void DroneRenderer::pack_selection_device(
    DeviceSwarmView state, const SelectionState& selection) {
    impl_->pack_selection_device_frame(state, selection);
}
#endif
void DroneRenderer::draw_shadow(bool enabled) { impl_->shadow(enabled); }
void DroneRenderer::set_sun_direction(const SkyManifest& sky) {
    impl_->set_sun_direction(sky);
}
void DroneRenderer::draw_opaque(
    const glm::mat4& view, const glm::mat4& projection,
    const Sky& sky, float time_seconds, bool shadows_enabled,
    const SkyManifest& sky_manifest, const LightingManifest& lighting,
    QualityPreset quality) {
    impl_->opaque(view, projection, sky, time_seconds, shadows_enabled,
                  sky_manifest, lighting, quality);
}

void DroneRenderer::draw_selection(
    const glm::mat4& view, const glm::mat4& projection,
    int viewport_width, int viewport_height) {
    impl_->selection(view, projection, viewport_width, viewport_height);
}
const PackedDroneCounts& DroneRenderer::counts() const noexcept {
    return impl_->packed;
}
unsigned int DroneRenderer::shadow_texture() const noexcept {
    return impl_->shadow_texture;
}
const glm::mat4& DroneRenderer::light_view_projection() const noexcept {
    return impl_->light_view_projection;
}

}  // namespace drone::render
