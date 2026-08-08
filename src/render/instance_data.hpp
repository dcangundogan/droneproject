#pragma once

#include <cstdint>

namespace drone::render {

// Compact host/GPU instance record. `rgba` is 0xAABBGGRR on the supported
// little-endian targets, so its bytes can be exposed directly as one
// normalized GL_RGBA/GL_UNSIGNED_BYTE vertex attribute.
struct Instance {
    float pos[3];
    float yaw;
    std::uint32_t rgba;
};

static_assert(sizeof(Instance) == 20);

// Status tints ported from viewer/src/scene/Drones.tsx. Crashed takes
// precedence so a stale armed bit cannot hide a wreck's state.
[[nodiscard]] constexpr std::uint32_t status_color(bool armed, bool crashed) noexcept {
    if (crashed) return 0xFF4D4DFFu;
    if (armed) return 0xFF88FF00u;
    return 0xFFFFFFFFu;
}

}  // namespace drone::render
