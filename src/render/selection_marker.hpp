#pragma once

#include "render/instance_data.hpp"
#include "render/replay/source.hpp"

#include <cstddef>
#include <span>

namespace drone::render {

class SelectionState;

inline constexpr std::uint32_t selection_marker_color = 0xFF1AA6FFu;

[[nodiscard]] std::size_t pack_selection_markers(
    const SelectionState& selection, const FrameView& frame,
    std::span<Instance> output) noexcept;

}  // namespace drone::render
