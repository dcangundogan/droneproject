#pragma once

#include "core/backend.hpp"
#include "render/replay/source.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

namespace drone {
class GroupRegistry;
}

namespace drone::render {

class SelectionState;
class TacticalMapView;

class TacticalMapRenderer {
public:
    TacticalMapRenderer();
    ~TacticalMapRenderer();
    TacticalMapRenderer(const TacticalMapRenderer&) = delete;
    TacticalMapRenderer& operator=(const TacticalMapRenderer&) = delete;

    void render(const FrameView& frame,
                std::optional<DeviceSwarmView> device,
                const GroupRegistry* groups,
                const SelectionState& selection,
                const TacticalMapView& view,
                int width, int height,
                int restore_width, int restore_height,
                double wall_time_seconds);
    [[nodiscard]] std::optional<std::size_t> pick(
        float normalized_x, float normalized_y) noexcept;
    [[nodiscard]] unsigned int texture() const noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] unsigned int position_buffer() const noexcept;
    [[nodiscard]] std::size_t capacity() const noexcept;
    void publish_device_positions(std::size_t count) noexcept;
    [[nodiscard]] bool consume_device_update_request() noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render
