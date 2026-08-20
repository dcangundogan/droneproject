#include "render/sky.hpp"

#include "render/gl/shader.hpp"

#include <glad/gl.h>
#include <stb_image.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>

#include <glm/common.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/matrix.hpp>
#include <glm/vec3.hpp>

namespace drone::render {
namespace {

constexpr float kTargetIntensity = 0.35F;
constexpr float kFadeSeconds = 0.35F;

constexpr std::string_view sky_vertex_shader = R"glsl(#version 450 core
out vec2 vNdc;
void main() {
    vec2 position = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    vNdc = position * 2.0 - 1.0;
    gl_Position = vec4(vNdc, 1.0, 1.0);
}
)glsl";

constexpr std::string_view sky_fragment_shader = R"glsl(#version 450 core
in vec2 vNdc;
layout(location = 0) out vec4 outColor;

uniform sampler2D uEnvironment;
uniform mat4 uInverseView;
uniform mat4 uInverseProjection;
uniform float uIntensity;
uniform bool uFallback;
uniform int uArtQuality;
uniform vec3 uFogColor;

vec3 neutralToneMap(vec3 color) {
    // Khronos PBR Neutral, matching Three NeutralToneMapping at exposure 1.0.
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
    if (uFallback) {
        vec3 fallback = vec3(8.0 / 255.0, 8.0 / 255.0, 16.0 / 255.0);
        if (uArtQuality > 0) {
            float horizon = exp(-abs(vNdc.y) * 4.0);
            fallback = mix(fallback, uFogColor * 1.8, horizon * 0.65);
        }
        outColor = vec4(fallback, 1.0);
        return;
    }
    vec4 view = uInverseProjection * vec4(vNdc, 1.0, 1.0);
    vec3 direction = normalize(mat3(uInverseView) * (view.xyz / view.w));
    float longitude = atan(direction.y, direction.x) / (2.0 * 3.14159265359) + 0.5;
    float latitude = acos(clamp(direction.z, -1.0, 1.0)) / 3.14159265359;
    vec3 radiance = texture(uEnvironment, vec2(longitude, latitude)).rgb;
    if (uArtQuality > 0) {
        float horizon = exp(-abs(direction.z) *
                            mix(16.0, 9.0, float(uArtQuality - 1) / 2.0));
        float lowerHemisphere = 1.0 - smoothstep(-0.28, 0.10, direction.z);
        vec3 aerial = uFogColor * mix(1.35, 1.75,
                                      float(uArtQuality) / 3.0);
        radiance = mix(radiance, aerial, horizon * 0.34 + lowerHemisphere * 0.42);
    }
    vec3 mapped = neutralToneMap(radiance * uIntensity);
    outColor = vec4(pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2)), 1.0);
}
)glsl";

[[nodiscard]] std::array<double, 9> sh_basis(double x, double y, double z) {
    return {
        0.28209479177387814,
        0.4886025119029199 * y,
        0.4886025119029199 * z,
        0.4886025119029199 * x,
        1.0925484305920792 * x * y,
        1.0925484305920792 * y * z,
        0.31539156525252005 * (3.0 * z * z - 1.0),
        1.0925484305920792 * x * z,
        0.5462742152960396 * (x * x - y * y),
    };
}

[[nodiscard]] std::array<glm::vec3, 9> project_irradiance(
    const float* pixels, int width, int height) {
    std::array<glm::dvec3, 9> coefficients{};
    const double delta_phi = 2.0 * std::numbers::pi / static_cast<double>(width);
    const double delta_theta = std::numbers::pi / static_cast<double>(height);
    for (int row = 0; row < height; ++row) {
        const double theta = std::numbers::pi *
            (static_cast<double>(row) + 0.5) / static_cast<double>(height);
        const double sin_theta = std::sin(theta);
        const double z = std::cos(theta);
        const double solid_angle = delta_phi * delta_theta * sin_theta;
        for (int column = 0; column < width; ++column) {
            const double phi = 2.0 * std::numbers::pi *
                (static_cast<double>(column) + 0.5) / static_cast<double>(width);
            const double x = sin_theta * std::cos(phi);
            const double y = sin_theta * std::sin(phi);
            const auto basis = sh_basis(x, y, z);
            const std::size_t pixel =
                (static_cast<std::size_t>(row) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(column)) * 3;
            const glm::dvec3 radiance{
                pixels[pixel], pixels[pixel + 1], pixels[pixel + 2]};
            for (std::size_t band = 0; band < coefficients.size(); ++band) {
                coefficients[band] += radiance * (basis[band] * solid_angle);
            }
        }
    }

    // Lambertian convolution factors for l=0, l=1, and l=2 turn projected
    // radiance into diffuse irradiance coefficients.
    constexpr std::array<double, 9> convolution{
        std::numbers::pi,
        2.0 * std::numbers::pi / 3.0,
        2.0 * std::numbers::pi / 3.0,
        2.0 * std::numbers::pi / 3.0,
        std::numbers::pi / 4.0,
        std::numbers::pi / 4.0,
        std::numbers::pi / 4.0,
        std::numbers::pi / 4.0,
        std::numbers::pi / 4.0,
    };
    std::array<glm::vec3, 9> result{};
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = glm::vec3(coefficients[index] * convolution[index]);
    }
    return result;
}

}  // namespace

struct Sky::Impl {
    ShaderProgram program{sky_vertex_shader, sky_fragment_shader};
    GLuint vao = 0;
    GLuint texture = 0;
    std::array<glm::vec3, 9> sh{};
    float elapsed = 0.0F;
    float exposure = 1.0F;
    bool fallback = true;

    explicit Impl(const std::filesystem::path& hdr_path) {
        glCreateVertexArrays(1, &vao);
        int width = 0;
        int height = 0;
        int channels = 0;
        using Pixels = std::unique_ptr<float, decltype(&stbi_image_free)>;
        const std::string filename = hdr_path.string();
        Pixels pixels{
            stbi_loadf(filename.c_str(), &width, &height, &channels, 3),
            &stbi_image_free};
        if (!pixels || width <= 0 || height <= 0) {
            return;
        }

        sh = project_irradiance(pixels.get(), width, height);
        glCreateTextures(GL_TEXTURE_2D, 1, &texture);
        glTextureStorage2D(texture, 1, GL_RGB16F, width, height);
        glTextureSubImage2D(texture, 0, 0, 0, width, height,
                            GL_RGB, GL_FLOAT, pixels.get());
        glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(texture, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTextureParameteri(texture, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        fallback = false;
    }

    ~Impl() {
        if (texture != 0) glDeleteTextures(1, &texture);
        if (vao != 0) glDeleteVertexArrays(1, &vao);
    }
};

Sky::Sky(const std::filesystem::path& hdr_path, float exposure)
    : impl_(std::make_unique<Impl>(hdr_path)) {
    set_exposure(exposure);
}

Sky::~Sky() = default;

void Sky::draw_background(const glm::mat4& view,
                          const glm::mat4& projection,
                          QualityPreset quality,
                          const std::array<float, 3>& fog_color) const {
    // R1 deliberately uses the equirect texture directly plus SH9 diffuse
    // irradiance. GGX-prefiltered specular waits for R2, when glossy
    // Paint_Gloss_* drone materials make it visible; R1 assets are roughness .95.
    impl_->program.use();
    const glm::mat4 inverse_view = glm::inverse(view);
    const glm::mat4 inverse_projection = glm::inverse(projection);
    glUniformMatrix4fv(impl_->program.uniform("uInverseView"), 1, GL_FALSE,
                       glm::value_ptr(inverse_view));
    glUniformMatrix4fv(impl_->program.uniform("uInverseProjection"), 1, GL_FALSE,
                       glm::value_ptr(inverse_projection));
    glUniform1f(impl_->program.uniform("uIntensity"), intensity());
    glUniform1i(impl_->program.uniform("uFallback"), impl_->fallback ? 1 : 0);
    glUniform1i(impl_->program.uniform("uArtQuality"),
                quality_settings(quality).art_level);
    glUniform3fv(impl_->program.uniform("uFogColor"), 1, fog_color.data());
    glUniform1i(impl_->program.uniform("uEnvironment"), 0);
    glBindTextureUnit(0, impl_->texture);

    glDepthMask(GL_FALSE);
    glDisable(GL_DEPTH_TEST);
    glBindVertexArray(impl_->vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    // SceneRoot.tsx:170 has a stale realistic-fog comment; the shipped branch
    // renders HdrSky with no fog. fogExp2(0x080810, 0.006) is debug-only.
}

const std::array<glm::vec3, 9>& Sky::irradiance() const noexcept {
    return impl_->sh;
}

float Sky::intensity() const noexcept {
    if (impl_->fallback) {
        return 0.0F;
    }
    return kTargetIntensity * impl_->exposure *
        std::clamp(impl_->elapsed / kFadeSeconds, 0.0F, 1.0F);
}

void Sky::set_exposure(float exposure) noexcept {
    impl_->exposure = std::max(exposure, 0.0F);
}

void Sky::advance(float delta_seconds) noexcept {
    if (delta_seconds > 0.0F) {
        impl_->elapsed = std::min(kFadeSeconds, impl_->elapsed + delta_seconds);
    }
}

bool Sky::using_fallback() const noexcept { return impl_->fallback; }

}  // namespace drone::render
