#include "render/selection_marker.hpp"

#include "render/selection_state.hpp"

#include <algorithm>

namespace drone::render {

std::size_t pack_selection_markers(
    const SelectionState& selection, const FrameView& frame,
    std::span<Instance> output) noexcept {
    if (frame.x == nullptr || frame.y == nullptr || frame.z == nullptr) return 0;
    std::size_t written = 0;
    for (const std::size_t index : selection.indices()) {
        if (index >= frame.count || written >= output.size()) continue;
        output[written++] = Instance{
            {frame.x[index], frame.y[index], frame.z[index] + 0.12F},
            0.0F, selection_marker_color};
    }
    return written;
}

}  // namespace drone::render
