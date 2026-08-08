#include "render/drone_lod.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <glm/geometric.hpp>
#include <glm/vec4.hpp>

namespace drone::render {
namespace {

constexpr unsigned char culled_lod = 0;
constexpr unsigned char l0_lod = 1;
constexpr unsigned char l1_lod = 2;
constexpr unsigned char l2_lod = 3;

[[nodiscard]] glm::vec4 row(const glm::mat4& matrix, int index) noexcept {
    return {matrix[0][index], matrix[1][index], matrix[2][index], matrix[3][index]};
}

[[nodiscard]] std::array<glm::vec4, 6> frustum_planes(
    const glm::mat4& view_projection) noexcept {
    const glm::vec4 r0 = row(view_projection, 0);
    const glm::vec4 r1 = row(view_projection, 1);
    const glm::vec4 r2 = row(view_projection, 2);
    const glm::vec4 r3 = row(view_projection, 3);
    std::array<glm::vec4, 6> planes{
        r3 + r0, r3 - r0, r3 + r1, r3 - r1, r3 + r2, r3 - r2};
    for (glm::vec4& plane : planes) {
        const float magnitude = glm::length(glm::vec3{plane});
        if (magnitude > 0.0F) plane /= magnitude;
    }
    return planes;
}

[[nodiscard]] bool sphere_visible(
    glm::vec3 position,
    float radius,
    const std::array<glm::vec4, 6>& planes) noexcept {
    for (const glm::vec4& plane : planes) {
        if (glm::dot(glm::vec3{plane}, position) + plane.w < -radius) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] Instance make_instance(
    const FrameView& frame, std::size_t index, bool realistic) noexcept {
    const std::uint32_t color = realistic
        ? 0xFFFFFFFFu
        : status_color(frame.armed[index] != 0, frame.crashed[index] != 0);
    return {{frame.x[index], frame.y[index], frame.z[index]},
            frame.yaw[index], color};
}

}  // namespace

DronePacker::DronePacker(DroneLodConfig config) : config_(config) {
    config_.l0_distance = std::max(config_.l0_distance, 0.0F);
    config_.l1_distance = std::max(config_.l1_distance, config_.l0_distance);
    config_.bounding_radius = std::max(config_.bounding_radius, 0.0F);
}

void DronePacker::reset(std::size_t capacity) {
    if (capacity <= lod_.size()) return;
    lod_.resize(capacity, culled_lod);
    l0_candidates_.reserve(capacity);
}

std::size_t DronePacker::capacity() const noexcept { return lod_.size(); }

PackedDroneCounts DronePacker::pack(
    const FrameView& frame,
    const glm::mat4& view_projection,
    glm::vec3 camera_position,
    bool realistic,
    std::span<Instance> l0_output,
    std::span<Instance> l1_output,
    std::span<Instance> l2_output) {
    reset(frame.count);
    std::fill_n(lod_.begin(), frame.count, culled_lod);
    l0_candidates_.clear();

    const auto planes = frustum_planes(view_projection);
    const float l0_squared = config_.l0_distance * config_.l0_distance;
    const float l1_squared = config_.l1_distance * config_.l1_distance;
    for (std::size_t index = 0; index < frame.count; ++index) {
        const glm::vec3 position{frame.x[index], frame.y[index], frame.z[index]};
        if (!sphere_visible(position, config_.bounding_radius, planes)) continue;
        const glm::vec3 offset = position - camera_position;
        const float distance_squared = glm::dot(offset, offset);
        if (distance_squared <= l0_squared) {
            l0_candidates_.push_back({distance_squared, index});
            lod_[index] = l1_lod;  // Overflow candidates are deliberately demoted.
        } else if (distance_squared <= l1_squared) {
            lod_[index] = l1_lod;
        } else {
            lod_[index] = l2_lod;
        }
    }

    const std::size_t l0_count = std::min(config_.l0_limit, l0_candidates_.size());
    const auto nearer = [](const Candidate& left, const Candidate& right) {
        if (left.distance_squared != right.distance_squared) {
            return left.distance_squared < right.distance_squared;
        }
        return left.index < right.index;
    };
    if (l0_count != 0 && l0_count < l0_candidates_.size()) {
        std::nth_element(
            l0_candidates_.begin(),
            l0_candidates_.begin() + static_cast<std::ptrdiff_t>(l0_count),
            l0_candidates_.end(), nearer);
    }
    for (std::size_t index = 0; index < l0_count; ++index) {
        lod_[l0_candidates_[index].index] = l0_lod;
    }

    PackedDroneCounts counts;
    for (std::size_t index = 0; index < frame.count; ++index) {
        switch (lod_[index]) {
            case l0_lod:
                if (counts.l0 < l0_output.size()) {
                    l0_output[counts.l0++] = make_instance(frame, index, realistic);
                } else {
                    ++counts.culled;
                }
                break;
            case l1_lod:
                if (counts.l1 < l1_output.size()) {
                    l1_output[counts.l1++] = make_instance(frame, index, realistic);
                } else {
                    ++counts.culled;
                }
                break;
            case l2_lod:
                if (counts.l2 < l2_output.size()) {
                    l2_output[counts.l2++] = make_instance(frame, index, realistic);
                } else {
                    ++counts.culled;
                }
                break;
            default:
                ++counts.culled;
                break;
        }
    }
    return counts;
}

}  // namespace drone::render
