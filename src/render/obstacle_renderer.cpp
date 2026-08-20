#include "render/obstacle_renderer.hpp"

#include "render/assets/gltf.hpp"
#include "render/assets/manifests.hpp"
#include "render/assets/obstacle_transform.hpp"
#include "render/gl/shader.hpp"
#include "render/sky.hpp"

#include <glad/gl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_inverse.hpp>

namespace drone::render {
namespace {

struct GpuInstance {
    std::array<float, 3> position{};
    float yaw = 0.0F;
    std::array<float, 3> scale{{1.0F, 1.0F, 1.0F}};
    std::uint32_t id = 0;
};

static_assert(sizeof(GpuInstance) == 8 * sizeof(float));

constexpr std::string_view model_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
layout(location = 3) in vec3 iPosition;
layout(location = 4) in float iYaw;
layout(location = 5) in vec3 iScale;
layout(location = 6) in uint iId;

uniform mat4 uView;
uniform mat4 uProjection;

out vec3 vNormal;
out vec2 vUv;
out vec3 vWorldPosition;
out float vObjectHeight;
flat out uint vInstanceId;

void main() {
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    vec3 world = yaw * (aPosition * iScale) + iPosition;
    vec3 inverseScale = 1.0 / max(abs(iScale), vec3(1e-8));
    vNormal = normalize(yaw * (aNormal * inverseScale));
    vUv = aUv;
    vWorldPosition = world;
    vObjectHeight = max(world.z - iPosition.z, 0.0);
    vInstanceId = iId;
    gl_Position = uProjection * uView * vec4(world, 1.0);
}
)glsl";

constexpr std::string_view model_fragment_shader = R"glsl(#version 450 core
in vec3 vNormal;
in vec2 vUv;
in vec3 vWorldPosition;
in float vObjectHeight;
flat in uint vInstanceId;
layout(location = 0) out vec4 outColor;

uniform vec4 uBaseColor;
uniform vec3 uIrradiance[9];
uniform float uEnvironmentIntensity;
uniform vec3 uSunDirection;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uAmbientColor;
uniform float uAmbientIntensity;
uniform vec3 uCameraPosition;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform float uAmbientBoost;
uniform float uMetallic;
uniform float uRoughness;
uniform bool uWindowMaterial;
uniform bool uRoofMaterial;
uniform int uArtQuality;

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
        0.282094792,
        0.488602512 * n.y,
        0.488602512 * n.z,
        0.488602512 * n.x,
        1.092548431 * n.x * n.y,
        1.092548431 * n.y * n.z,
        0.315391565 * (3.0 * n.z * n.z - 1.0),
        1.092548431 * n.x * n.z,
        0.546274215 * (n.x * n.x - n.y * n.y));
    vec3 result = vec3(0.0);
    for (int i = 0; i < 9; ++i) result += uIrradiance[i] * basis[i];
    return max(result, vec3(0.0));
}

void main() {
    vec3 normal = normalize(vNormal);
    vec3 sun = normalize(uSunDirection);
    float direct = max(dot(normal, sun), 0.0);
    vec3 environment = shIrradiance(normal) * uEnvironmentIntensity;
    vec3 light = uAmbientColor * uAmbientIntensity +
        uSunColor * uSunIntensity * direct + environment;
    if (uArtQuality == 0) {
        vec3 mapped = neutralToneMap(uBaseColor.rgb * light);
        outColor = vec4(pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2)),
                        uBaseColor.a);
        return;
    }

    float seed = fract(sin(float(vInstanceId) * 12.9898) * 43758.5453);
    vec3 base = uBaseColor.rgb * mix(0.93, 1.07, seed);
    float roughness = clamp(uRoughness, 0.05, 1.0);
    float metallic = clamp(uMetallic, 0.0, 1.0);
    if (uRoofMaterial) {
        float seam = smoothstep(0.0, 0.08, fract(vUv.y * 22.0));
        base *= mix(0.72, 1.04, seam);
        roughness = max(roughness, 0.72);
    }
    if (uWindowMaterial) {
        float paneX = smoothstep(0.04, 0.12, fract(vUv.x * 8.0)) *
                      (1.0 - smoothstep(0.88, 0.96, fract(vUv.x * 8.0)));
        float paneY = smoothstep(0.04, 0.12, fract(vUv.y * 12.0)) *
                      (1.0 - smoothstep(0.88, 0.96, fract(vUv.y * 12.0)));
        base = mix(vec3(0.025, 0.055, 0.09),
                   vec3(0.18, 0.32, 0.42), seed * 0.55);
        base *= mix(0.28, 1.0, paneX * paneY);
        roughness = 0.18;
        metallic = 0.12;
    }
    vec3 viewDirection = normalize(uCameraPosition - vWorldPosition);
    vec3 halfDirection = normalize(sun + viewDirection);
    float specular = pow(max(dot(normal, halfDirection), 0.0),
                         mix(128.0, 5.0, roughness));
    vec3 directLight = uSunColor * uSunIntensity * direct;
    vec3 artLight = uAmbientColor * uAmbientIntensity * uAmbientBoost +
                    directLight + environment;
    vec3 lit = base * artLight +
        mix(vec3(0.04), base, metallic) * specular * directLight;
    if (uWindowMaterial) lit += base * (0.10 + 0.08 * seed);
    float contact = 1.0 - 0.24 * exp(-vObjectHeight * 0.85);
    lit *= contact;
    vec3 mapped = neutralToneMap(lit);
    float distanceToCamera = length(uCameraPosition - vWorldPosition);
    float fog = 1.0 - exp(-uFogDensity * distanceToCamera);
    mapped = mix(mapped, uFogColor, clamp(fog, 0.0, 0.94));
    outColor = vec4(pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2)),
                    uBaseColor.a);
}
)glsl";

constexpr std::string_view fallback_vertex_shader = R"glsl(#version 450 core
layout(location = 0) in vec3 aPosition;
layout(location = 3) in vec3 iPosition;
layout(location = 4) in float iYaw;
layout(location = 5) in vec3 iScale;
uniform mat4 uView;
uniform mat4 uProjection;
void main() {
    float c = cos(iYaw);
    float s = sin(iYaw);
    mat3 yaw = mat3(c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0);
    vec3 world = yaw * (aPosition * iScale) + iPosition;
    gl_Position = uProjection * uView * vec4(world, 1.0);
}
)glsl";

constexpr std::string_view fallback_fragment_shader = R"glsl(#version 450 core
uniform vec3 uColor;
layout(location = 0) out vec4 outColor;
void main() { outColor = vec4(uColor, 1.0); }
)glsl";

[[nodiscard]] GLsizei checked_count(std::size_t count, const char* label) {
    if (count > static_cast<std::size_t>(std::numeric_limits<GLsizei>::max())) {
        throw std::runtime_error(std::string(label) + " exceeds OpenGL count range");
    }
    return static_cast<GLsizei>(count);
}

void configure_instance_attributes(GLuint vao, GLuint buffer) {
    glVertexArrayVertexBuffer(vao, 1, buffer, 0, sizeof(GpuInstance));
    glEnableVertexArrayAttrib(vao, 3);
    glVertexArrayAttribFormat(
        vao, 3, 3, GL_FLOAT, GL_FALSE,
        static_cast<GLuint>(offsetof(GpuInstance, position)));
    glVertexArrayAttribBinding(vao, 3, 1);
    glEnableVertexArrayAttrib(vao, 4);
    glVertexArrayAttribFormat(
        vao, 4, 1, GL_FLOAT, GL_FALSE,
        static_cast<GLuint>(offsetof(GpuInstance, yaw)));
    glVertexArrayAttribBinding(vao, 4, 1);
    glEnableVertexArrayAttrib(vao, 5);
    glVertexArrayAttribFormat(
        vao, 5, 3, GL_FLOAT, GL_FALSE,
        static_cast<GLuint>(offsetof(GpuInstance, scale)));
    glVertexArrayAttribBinding(vao, 5, 1);
    glEnableVertexArrayAttrib(vao, 6);
    glVertexArrayAttribIFormat(
        vao, 6, 1, GL_UNSIGNED_INT,
        static_cast<GLuint>(offsetof(GpuInstance, id)));
    glVertexArrayAttribBinding(vao, 6, 1);
    glVertexArrayBindingDivisor(vao, 1, 1);
}

[[nodiscard]] GpuInstance make_instance(
    const ObstaclePlacement& placement, std::uint32_t id = 0) {
    return {{placement.position.x, placement.position.y, placement.position.z},
            placement.yaw_radians,
            {placement.scale.x, placement.scale.y, placement.scale.z}, id};
}

[[nodiscard]] GpuInstance make_fallback_instance(
    const Obstacle& obstacle, std::uint32_t id = 0) {
    GpuInstance instance;
    instance.id = id;
    instance.position = {
        obstacle.center.x, obstacle.center.y, obstacle.center.z};
    switch (obstacle.type) {
        case ObstacleType::box:
            instance.scale = {
                obstacle.extents.x * 2.0F,
                obstacle.extents.y * 2.0F,
                obstacle.extents.z * 2.0F};
            break;
        case ObstacleType::cylinder:
            instance.scale = {
                obstacle.radius * 2.0F,
                obstacle.radius * 2.0F,
                obstacle.half_height * 2.0F};
            break;
        case ObstacleType::sphere:
            instance.scale = {
                obstacle.radius * 2.0F,
                obstacle.radius * 2.0F,
                obstacle.radius * 2.0F};
            break;
    }
    return instance;
}

struct MaterialGpu {
    GLuint vao = 0;
    GLuint vertex_buffer = 0;
    GLuint index_buffer = 0;
    GLuint instance_buffer = 0;
    GLsizei index_count = 0;
    GLsizei instance_count = 0;
    glm::vec4 base_color{1.0F};
    float metallic = 1.0F;
    float roughness = 1.0F;
    bool window_material = false;
    bool roof_material = false;
    std::vector<GpuInstance> pending;

    explicit MaterialGpu(const MaterialGroup& group)
        : index_count(checked_count(group.indices.size(), "obstacle index count")),
          base_color(group.base_color), metallic(group.metallic),
          roughness(group.roughness) {
        std::string material_name = group.material_name;
        std::transform(
            material_name.begin(), material_name.end(), material_name.begin(),
            [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
        window_material = material_name.find("glass") != std::string::npos ||
                          material_name.find("window") != std::string::npos;
        roof_material = material_name.find("roof") != std::string::npos ||
                        material_name.find("tile") != std::string::npos;
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vertex_buffer);
        glCreateBuffers(1, &index_buffer);
        glCreateBuffers(1, &instance_buffer);
        glNamedBufferStorage(
            vertex_buffer,
            static_cast<GLsizeiptr>(group.vertices.size() * sizeof(MeshVertex)),
            group.vertices.data(), 0);
        glNamedBufferStorage(
            index_buffer,
            static_cast<GLsizeiptr>(group.indices.size() * sizeof(std::uint32_t)),
            group.indices.data(), 0);
        glNamedBufferData(instance_buffer, sizeof(GpuInstance), nullptr,
                          GL_DYNAMIC_DRAW);
        glVertexArrayVertexBuffer(vao, 0, vertex_buffer, 0, sizeof(MeshVertex));
        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(
            vao, 0, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(MeshVertex, position)));
        glVertexArrayAttribBinding(vao, 0, 0);
        glEnableVertexArrayAttrib(vao, 1);
        glVertexArrayAttribFormat(
            vao, 1, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(MeshVertex, normal)));
        glVertexArrayAttribBinding(vao, 1, 0);
        glEnableVertexArrayAttrib(vao, 2);
        glVertexArrayAttribFormat(
            vao, 2, 2, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(offsetof(MeshVertex, uv)));
        glVertexArrayAttribBinding(vao, 2, 0);
        glVertexArrayElementBuffer(vao, index_buffer);
        configure_instance_attributes(vao, instance_buffer);
    }

    ~MaterialGpu() {
        if (instance_buffer != 0) glDeleteBuffers(1, &instance_buffer);
        if (index_buffer != 0) glDeleteBuffers(1, &index_buffer);
        if (vertex_buffer != 0) glDeleteBuffers(1, &vertex_buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }

    MaterialGpu(const MaterialGpu&) = delete;
    MaterialGpu& operator=(const MaterialGpu&) = delete;

    void upload() {
        instance_count = checked_count(pending.size(), "obstacle instance count");
        const std::size_t bytes = std::max<std::size_t>(
            sizeof(GpuInstance), pending.size() * sizeof(GpuInstance));
        glNamedBufferData(instance_buffer, static_cast<GLsizeiptr>(bytes),
                          pending.empty() ? nullptr : pending.data(), GL_DYNAMIC_DRAW);
    }
};

struct VariantGpu {
    std::vector<std::unique_ptr<MaterialGpu>> materials;
    [[nodiscard]] bool usable() const noexcept { return !materials.empty(); }
};

struct SubtypeGpu {
    ObstacleSubtypeEntry manifest;
    std::vector<VariantGpu> variants;
};

[[nodiscard]] std::pair<std::vector<float>, std::vector<std::uint32_t>>
box_lines() {
    std::vector<float> vertices{
        -0.5F, -0.5F, -0.5F,  0.5F, -0.5F, -0.5F,
         0.5F,  0.5F, -0.5F, -0.5F,  0.5F, -0.5F,
        -0.5F, -0.5F,  0.5F,  0.5F, -0.5F,  0.5F,
         0.5F,  0.5F,  0.5F, -0.5F,  0.5F,  0.5F,
    };
    std::vector<std::uint32_t> indices{
        0,1, 1,2, 2,3, 3,0, 4,5, 5,6, 6,7, 7,4,
        0,4, 1,5, 2,6, 3,7};
    return {std::move(vertices), std::move(indices)};
}

[[nodiscard]] std::pair<std::vector<float>, std::vector<std::uint32_t>>
cylinder_lines() {
    constexpr int segments = 24;
    std::vector<float> vertices;
    std::vector<std::uint32_t> indices;
    vertices.reserve(segments * 2 * 3);
    indices.reserve(segments * 6);
    for (int ring = 0; ring < 2; ++ring) {
        const float z = ring == 0 ? -0.5F : 0.5F;
        for (int index = 0; index < segments; ++index) {
            const float angle = 2.0F * 3.14159265359F *
                static_cast<float>(index) / static_cast<float>(segments);
            vertices.insert(vertices.end(),
                            {0.5F * std::cos(angle), 0.5F * std::sin(angle), z});
        }
    }
    for (int index = 0; index < segments; ++index) {
        const auto next = static_cast<std::uint32_t>((index + 1) % segments);
        const auto current = static_cast<std::uint32_t>(index);
        indices.insert(indices.end(), {
            current, next,
            current + segments, next + segments,
            current, current + segments});
    }
    return {std::move(vertices), std::move(indices)};
}

[[nodiscard]] std::pair<std::vector<float>, std::vector<std::uint32_t>>
sphere_lines() {
    constexpr int segments = 32;
    std::vector<float> vertices;
    std::vector<std::uint32_t> indices;
    vertices.reserve(3 * segments * 3);
    indices.reserve(3 * segments * 2);
    for (int circle = 0; circle < 3; ++circle) {
        const std::uint32_t base = static_cast<std::uint32_t>(vertices.size() / 3);
        for (int index = 0; index < segments; ++index) {
            const float angle = 2.0F * 3.14159265359F *
                static_cast<float>(index) / static_cast<float>(segments);
            const float a = 0.5F * std::cos(angle);
            const float b = 0.5F * std::sin(angle);
            if (circle == 0) vertices.insert(vertices.end(), {a, b, 0.0F});
            if (circle == 1) vertices.insert(vertices.end(), {a, 0.0F, b});
            if (circle == 2) vertices.insert(vertices.end(), {0.0F, a, b});
        }
        for (int index = 0; index < segments; ++index) {
            indices.push_back(base + static_cast<std::uint32_t>(index));
            indices.push_back(base + static_cast<std::uint32_t>((index + 1) % segments));
        }
    }
    return {std::move(vertices), std::move(indices)};
}

struct PrimitiveGpu {
    GLuint vao = 0;
    GLuint vertex_buffer = 0;
    GLuint index_buffer = 0;
    GLuint realistic_buffer = 0;
    GLuint debug_buffer = 0;
    GLsizei index_count = 0;
    GLsizei realistic_count = 0;
    GLsizei debug_count = 0;
    std::vector<GpuInstance> realistic;
    std::vector<GpuInstance> debug;
    glm::vec3 color{};

    PrimitiveGpu(std::pair<std::vector<float>, std::vector<std::uint32_t>> geometry,
                 glm::vec3 color_in)
        : index_count(checked_count(geometry.second.size(), "fallback index count")),
          color(color_in) {
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &vertex_buffer);
        glCreateBuffers(1, &index_buffer);
        glCreateBuffers(1, &realistic_buffer);
        glCreateBuffers(1, &debug_buffer);
        glNamedBufferStorage(
            vertex_buffer,
            static_cast<GLsizeiptr>(geometry.first.size() * sizeof(float)),
            geometry.first.data(), 0);
        glNamedBufferStorage(
            index_buffer,
            static_cast<GLsizeiptr>(geometry.second.size() * sizeof(std::uint32_t)),
            geometry.second.data(), 0);
        glNamedBufferData(realistic_buffer, sizeof(GpuInstance), nullptr, GL_DYNAMIC_DRAW);
        glNamedBufferData(debug_buffer, sizeof(GpuInstance), nullptr, GL_DYNAMIC_DRAW);
        glVertexArrayVertexBuffer(vao, 0, vertex_buffer, 0, 3 * sizeof(float));
        glEnableVertexArrayAttrib(vao, 0);
        glVertexArrayAttribFormat(vao, 0, 3, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(vao, 0, 0);
        glVertexArrayElementBuffer(vao, index_buffer);
        configure_instance_attributes(vao, realistic_buffer);
    }

    ~PrimitiveGpu() {
        if (debug_buffer != 0) glDeleteBuffers(1, &debug_buffer);
        if (realistic_buffer != 0) glDeleteBuffers(1, &realistic_buffer);
        if (index_buffer != 0) glDeleteBuffers(1, &index_buffer);
        if (vertex_buffer != 0) glDeleteBuffers(1, &vertex_buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }

    PrimitiveGpu(const PrimitiveGpu&) = delete;
    PrimitiveGpu& operator=(const PrimitiveGpu&) = delete;

    void upload() {
        realistic_count = checked_count(realistic.size(), "fallback instance count");
        debug_count = checked_count(debug.size(), "debug instance count");
        const auto upload_one = [](GLuint buffer, const std::vector<GpuInstance>& values) {
            const std::size_t bytes = std::max<std::size_t>(
                sizeof(GpuInstance), values.size() * sizeof(GpuInstance));
            glNamedBufferData(buffer, static_cast<GLsizeiptr>(bytes),
                              values.empty() ? nullptr : values.data(), GL_DYNAMIC_DRAW);
        };
        upload_one(realistic_buffer, realistic);
        upload_one(debug_buffer, debug);
    }
};

constexpr std::string_view picking_vertex_shader = R"glsl(#version 450 core
layout(location = 3) in vec3 iPosition;
layout(location = 5) in vec3 iScale;
layout(location = 6) in uint iId;
uniform mat4 uView;
uniform mat4 uProjection;
flat out uint vId;
const vec3 vertices[36] = vec3[](
 vec3(-.5,-.5,-.5),vec3(.5,-.5,-.5),vec3(.5,.5,-.5), vec3(-.5,-.5,-.5),vec3(.5,.5,-.5),vec3(-.5,.5,-.5),
 vec3(-.5,-.5,.5),vec3(.5,.5,.5),vec3(.5,-.5,.5), vec3(-.5,-.5,.5),vec3(-.5,.5,.5),vec3(.5,.5,.5),
 vec3(-.5,-.5,-.5),vec3(-.5,-.5,.5),vec3(.5,-.5,.5), vec3(-.5,-.5,-.5),vec3(.5,-.5,.5),vec3(.5,-.5,-.5),
 vec3(-.5,.5,-.5),vec3(.5,.5,.5),vec3(-.5,.5,.5), vec3(-.5,.5,-.5),vec3(.5,.5,-.5),vec3(.5,.5,.5),
 vec3(-.5,-.5,-.5),vec3(-.5,.5,-.5),vec3(-.5,.5,.5), vec3(-.5,-.5,-.5),vec3(-.5,.5,.5),vec3(-.5,-.5,.5),
 vec3(.5,-.5,-.5),vec3(.5,-.5,.5),vec3(.5,.5,.5), vec3(.5,-.5,-.5),vec3(.5,.5,.5),vec3(.5,.5,-.5));
void main() {
    vec3 world = vertices[gl_VertexID] * iScale + iPosition;
    gl_Position = uProjection * uView * vec4(world, 1.0);
    vId = iId;
})glsl";

constexpr std::string_view picking_fragment_shader = R"glsl(#version 450 core
flat in uint vId;
layout(location = 0) out uint outId;
void main() { outId = vId; }
)glsl";

struct PickingGpu {
    ShaderProgram program{picking_vertex_shader, picking_fragment_shader};
    GLuint vao = 0;
    GLuint buffer = 0;
    GLuint framebuffer = 0;
    GLuint color = 0;
    GLuint depth = 0;
    int width = 0;
    int height = 0;
    GLsizei count = 0;

    PickingGpu() {
        glCreateVertexArrays(1, &vao);
        glCreateBuffers(1, &buffer);
        glNamedBufferData(buffer, sizeof(GpuInstance), nullptr, GL_DYNAMIC_DRAW);
        configure_instance_attributes(vao, buffer);
        glCreateFramebuffers(1, &framebuffer);
    }

    ~PickingGpu() {
        if (depth != 0) glDeleteRenderbuffers(1, &depth);
        if (color != 0) glDeleteTextures(1, &color);
        if (framebuffer != 0) glDeleteFramebuffers(1, &framebuffer);
        if (buffer != 0) glDeleteBuffers(1, &buffer);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }

    void upload(const std::vector<Obstacle>& obstacles) {
        std::vector<GpuInstance> values;
        values.reserve(obstacles.size());
        for (std::size_t index = 0; index < obstacles.size(); ++index) {
            values.push_back(make_fallback_instance(
                obstacles[index], static_cast<std::uint32_t>(index + 1)));
        }
        count = checked_count(values.size(), "picking instance count");
        const std::size_t bytes = std::max<std::size_t>(
            sizeof(GpuInstance), values.size() * sizeof(GpuInstance));
        glNamedBufferData(buffer, static_cast<GLsizeiptr>(bytes),
                          values.empty() ? nullptr : values.data(), GL_DYNAMIC_DRAW);
    }

    void resize(int requested_width, int requested_height) {
        if (requested_width == width && requested_height == height) return;
        width = std::max(requested_width, 1);
        height = std::max(requested_height, 1);
        if (depth != 0) glDeleteRenderbuffers(1, &depth);
        if (color != 0) glDeleteTextures(1, &color);
        glCreateTextures(GL_TEXTURE_2D, 1, &color);
        glTextureStorage2D(color, 1, GL_R32UI, width, height);
        glTextureParameteri(color, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTextureParameteri(color, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glCreateRenderbuffers(1, &depth);
        glNamedRenderbufferStorage(depth, GL_DEPTH_COMPONENT24, width, height);
        glNamedFramebufferTexture(framebuffer, GL_COLOR_ATTACHMENT0, color, 0);
        glNamedFramebufferRenderbuffer(
            framebuffer, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth);
        constexpr GLenum draw_buffer = GL_COLOR_ATTACHMENT0;
        glNamedFramebufferDrawBuffers(framebuffer, 1, &draw_buffer);
        if (glCheckNamedFramebufferStatus(framebuffer, GL_FRAMEBUFFER) !=
            GL_FRAMEBUFFER_COMPLETE) {
            throw std::runtime_error("obstacle picking framebuffer is incomplete");
        }
    }

    std::optional<std::size_t> pick(
        const glm::mat4& view, const glm::mat4& projection,
        int requested_width, int requested_height, int x, int y) {
        if (x < 0 || y < 0 || x >= requested_width || y >= requested_height || count == 0) {
            return std::nullopt;
        }
        resize(requested_width, requested_height);
        GLint previous_framebuffer = 0;
        GLint previous_viewport[4]{};
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &previous_framebuffer);
        glGetIntegerv(GL_VIEWPORT, previous_viewport);
        const GLboolean blend = glIsEnabled(GL_BLEND);
        glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
        glViewport(0, 0, width, height);
        constexpr GLuint empty = 0;
        constexpr GLfloat far_depth = 1.0F;
        glClearBufferuiv(GL_COLOR, 0, &empty);
        glClearBufferfv(GL_DEPTH, 0, &far_depth);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        program.use();
        glUniformMatrix4fv(program.uniform("uView"), 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(program.uniform("uProjection"), 1, GL_FALSE, glm::value_ptr(projection));
        glBindVertexArray(vao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, 36, count);
        GLuint id = 0;
        glReadPixels(x, y, 1, 1, GL_RED_INTEGER, GL_UNSIGNED_INT, &id);
        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previous_framebuffer));
        glViewport(previous_viewport[0], previous_viewport[1],
                   previous_viewport[2], previous_viewport[3]);
        if (blend) glEnable(GL_BLEND);
        return id == 0 ? std::nullopt
                       : std::optional<std::size_t>{static_cast<std::size_t>(id - 1)};
    }
};

[[nodiscard]] std::size_t type_index(ObstacleType type) noexcept {
    switch (type) {
        case ObstacleType::sphere: return 0;
        case ObstacleType::cylinder: return 1;
        case ObstacleType::box: return 2;
    }
    return 0;
}

}  // namespace

struct ObstacleRenderer::Impl {
    ShaderProgram model_program{model_vertex_shader, model_fragment_shader};
    ShaderProgram fallback_program{fallback_vertex_shader, fallback_fragment_shader};
    std::map<std::string, SubtypeGpu> subtypes;
    std::array<std::unique_ptr<PrimitiveGpu>, 3> primitives;
    PickingGpu picking;
    std::vector<std::string> warning_list;
    std::set<std::string> warned_unknown;
    std::size_t fallback_obstacles = 0;

    Impl(const std::filesystem::path& asset_dir,
         const ObstacleManifest& manifest)
        : primitives{
              std::make_unique<PrimitiveGpu>(sphere_lines(), glm::vec3{1.0F, 0.55F, 0.2F}),
              std::make_unique<PrimitiveGpu>(cylinder_lines(), glm::vec3{0.3F, 0.75F, 1.0F}),
              std::make_unique<PrimitiveGpu>(box_lines(), glm::vec3{1.0F, 0.85F, 0.2F})} {
        for (const auto& [name, entry] : manifest.subtypes) {
            SubtypeGpu subtype;
            subtype.manifest = entry;
            subtype.variants.resize(static_cast<std::size_t>(entry.variants));
            for (int variant = 0; variant < entry.variants; ++variant) {
                const auto path = resolve_variant_path(
                    asset_dir / entry.folder,
                    variant, entry.variants, entry.extension);
                if (!path.has_value()) {
                    warning_list.emplace_back(
                        name + " variant " + std::to_string(variant) +
                        ": model file not found");
                    continue;
                }
                try {
                    LoadedModel model = load_model(
                        *path, {}, blocked_materials_for(name));
                    for (std::string& warning : model.warnings) {
                        warning_list.emplace_back(
                            name + " variant " + std::to_string(variant) +
                            ": " + std::move(warning));
                    }
                    for (const MaterialGroup& group : model.body) {
                        if (!group.vertices.empty() && !group.indices.empty()) {
                            subtype.variants[static_cast<std::size_t>(variant)]
                                .materials.push_back(
                                    std::make_unique<MaterialGpu>(group));
                        }
                    }
                    if (!subtype.variants[static_cast<std::size_t>(variant)].usable()) {
                        warning_list.emplace_back(
                            name + " variant " + std::to_string(variant) +
                            ": no usable body meshes");
                    }
                } catch (const std::exception& error) {
                    // obstacleLoader.ts:114-118: isolate failure to this exact
                    // variant so a broken sibling cannot drop the subtype.
                    warning_list.emplace_back(
                        name + " variant " + std::to_string(variant) +
                        ": " + error.what());
                }
            }
            subtypes.emplace(name, std::move(subtype));
        }
    }

    void add_fallback(const Obstacle& obstacle, bool realistic) {
        PrimitiveGpu& primitive = *primitives[type_index(obstacle.type)];
        const GpuInstance instance = make_fallback_instance(obstacle);
        primitive.debug.push_back(instance);
        if (realistic) {
            primitive.realistic.push_back(instance);
            ++fallback_obstacles;
        }
    }

    void set(const std::vector<Obstacle>& obstacles) {
        fallback_obstacles = 0;
        for (auto& [name, subtype] : subtypes) {
            static_cast<void>(name);
            for (VariantGpu& variant : subtype.variants) {
                for (auto& material : variant.materials) material->pending.clear();
            }
        }
        for (auto& primitive : primitives) {
            primitive->realistic.clear();
            primitive->debug.clear();
        }

        std::map<std::string, std::size_t> subtype_indices;
        for (std::size_t obstacle_index = 0;
             obstacle_index < obstacles.size(); ++obstacle_index) {
            const Obstacle& obstacle = obstacles[obstacle_index];
            const auto subtype_match = subtypes.find(obstacle.subtype);
            if (subtype_match == subtypes.end()) {
                add_fallback(obstacle, true);
                if (warned_unknown.insert(obstacle.subtype).second) {
                    warning_list.emplace_back(
                        "unknown obstacle subtype '" + obstacle.subtype +
                        "'; using primitive hitbox");
                }
                continue;
            }

            SubtypeGpu& subtype = subtype_match->second;
            const std::size_t subtype_index = subtype_indices[obstacle.subtype]++;
            const int variant_index = resolve_variant(
                obstacle, subtype.manifest.variants, subtype_index);
            if (variant_index < 0 ||
                static_cast<std::size_t>(variant_index) >= subtype.variants.size() ||
                !subtype.variants[static_cast<std::size_t>(variant_index)].usable()) {
                add_fallback(obstacle, true);
                continue;
            }

            // Every obstacle also enters the debug-only primitive set.
            add_fallback(obstacle, false);
            const std::size_t override_index =
                static_cast<std::size_t>(variant_index);
            const VariantOverride override_ = override_index <
                    subtype.manifest.variant_overrides.size()
                ? subtype.manifest.variant_overrides[override_index]
                : VariantOverride{};
            const GpuInstance instance = make_instance(
                place_obstacle(obstacle, subtype.manifest.scale,
                               subtype.manifest.sizing, override_),
                static_cast<std::uint32_t>(obstacle_index + 1U));
            for (auto& material :
                 subtype.variants[override_index].materials) {
                material->pending.push_back(instance);
            }
        }

        for (auto& [name, subtype] : subtypes) {
            static_cast<void>(name);
            for (VariantGpu& variant : subtype.variants) {
                for (auto& material : variant.materials) material->upload();
            }
        }
        for (auto& primitive : primitives) primitive->upload();
        picking.upload(obstacles);
    }

    void draw_models(const glm::mat4& view, const glm::mat4& projection,
                     const Sky& sky, const SkyManifest& sky_manifest,
                     const LightingManifest& lighting,
                     QualityPreset quality_preset) const {
        model_program.use();
        glUniformMatrix4fv(model_program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(model_program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glUniform3fv(model_program.uniform("uIrradiance[0]"), 9,
                     glm::value_ptr(sky.irradiance()[0]));
        glUniform1f(model_program.uniform("uEnvironmentIntensity"), sky.intensity());
        const auto sun_direction = environment_sun_direction(sky_manifest);
        glUniform3fv(model_program.uniform("uSunDirection"), 1,
                     sun_direction.data());
        glUniform3fv(model_program.uniform("uSunColor"), 1,
                     lighting.sun_color.data());
        glUniform1f(model_program.uniform("uSunIntensity"),
                    lighting.sun_intensity);
        glUniform3fv(model_program.uniform("uAmbientColor"), 1,
                     lighting.ambient_color.data());
        glUniform1f(model_program.uniform("uAmbientIntensity"),
                    lighting.ambient_intensity);
        const QualitySettings quality = quality_settings(quality_preset);
        const glm::mat4 inverse_view = glm::inverse(view);
        const glm::vec3 camera_position = glm::vec3{inverse_view[3]};
        glUniform3fv(model_program.uniform("uCameraPosition"), 1,
                     glm::value_ptr(camera_position));
        glUniform3fv(model_program.uniform("uFogColor"), 1,
                     lighting.fog_color.data());
        glUniform1f(model_program.uniform("uFogDensity"),
                    std::max(lighting.fog_density, quality.fog_density));
        glUniform1f(model_program.uniform("uAmbientBoost"), quality.ambient_boost);
        glUniform1i(model_program.uniform("uArtQuality"), quality.art_level);
        for (const auto& [name, subtype] : subtypes) {
            static_cast<void>(name);
            for (const VariantGpu& variant : subtype.variants) {
                for (const auto& material : variant.materials) {
                    if (material->instance_count == 0) continue;
                    glUniform4fv(model_program.uniform("uBaseColor"), 1,
                                 glm::value_ptr(material->base_color));
                    glUniform1f(model_program.uniform("uMetallic"),
                                material->metallic);
                    glUniform1f(model_program.uniform("uRoughness"),
                                material->roughness);
                    glUniform1i(model_program.uniform("uWindowMaterial"),
                                material->window_material ? 1 : 0);
                    glUniform1i(model_program.uniform("uRoofMaterial"),
                                material->roof_material ? 1 : 0);
                    glBindVertexArray(material->vao);
                    glDrawElementsInstanced(
                        GL_TRIANGLES, material->index_count, GL_UNSIGNED_INT,
                        nullptr, material->instance_count);
                }
            }
        }
    }

    void draw_fallbacks(const glm::mat4& view, const glm::mat4& projection,
                        bool debug) const {
        fallback_program.use();
        glUniformMatrix4fv(fallback_program.uniform("uView"), 1, GL_FALSE,
                           glm::value_ptr(view));
        glUniformMatrix4fv(fallback_program.uniform("uProjection"), 1, GL_FALSE,
                           glm::value_ptr(projection));
        glLineWidth(1.5F);
        for (const auto& primitive : primitives) {
            const GLsizei count = debug
                ? primitive->debug_count : primitive->realistic_count;
            if (count == 0) continue;
            glUniform3fv(fallback_program.uniform("uColor"), 1,
                         glm::value_ptr(primitive->color));
            glVertexArrayVertexBuffer(
                primitive->vao, 1,
                debug ? primitive->debug_buffer : primitive->realistic_buffer,
                0, sizeof(GpuInstance));
            glBindVertexArray(primitive->vao);
            glDrawElementsInstanced(
                GL_LINES, primitive->index_count, GL_UNSIGNED_INT, nullptr, count);
        }
        glLineWidth(1.0F);
    }
};

ObstacleRenderer::ObstacleRenderer(
    const std::filesystem::path& pack_dir,
    const ObstacleManifest& manifest)
    : impl_(std::make_unique<Impl>(pack_dir, manifest)) {}

ObstacleRenderer::~ObstacleRenderer() = default;

void ObstacleRenderer::set_obstacles(const std::vector<Obstacle>& obstacles) {
    impl_->set(obstacles);
}

void ObstacleRenderer::draw(
    const glm::mat4& view, const glm::mat4& projection,
    const Sky& sky, bool realistic, const SkyManifest& sky_manifest,
    const LightingManifest& lighting, QualityPreset quality) const {
    if (realistic) {
        impl_->draw_models(
            view, projection, sky, sky_manifest, lighting, quality);
        impl_->draw_fallbacks(view, projection, false);
    } else {
        // Obstacles.tsx:65-72 forces primitive hitboxes for every obstacle.
        impl_->draw_fallbacks(view, projection, true);
    }
}

void ObstacleRenderer::draw_hitboxes(
    const glm::mat4& view, const glm::mat4& projection) const {
    impl_->draw_fallbacks(view, projection, true);
}

std::optional<std::size_t> ObstacleRenderer::pick(
    const glm::mat4& view, const glm::mat4& projection,
    int width, int height, int x, int y) {
    return impl_->picking.pick(view, projection, width, height, x, y);
}

void ObstacleRenderer::prepare_picking(int width, int height) {
    impl_->picking.resize(width, height);
}

std::size_t ObstacleRenderer::fallback_count() const noexcept {
    return impl_->fallback_obstacles;
}

const std::vector<std::string>& ObstacleRenderer::warnings() const noexcept {
    return impl_->warning_list;
}

}  // namespace drone::render
