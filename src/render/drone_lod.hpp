#pragma once

#include "render/instance_data.hpp"
#include "render/replay/source.hpp"

#include <cstddef>
#include <span>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

namespace drone::render {

struct DroneLodConfig {
    float l0_distance = 75.0F;
    float l1_distance = 220.0F;
    std::size_t l0_limit = 500;
    float bounding_radius = 1.5F;
};

struct PackedDroneCounts {
    std::size_t l0 = 0;
    std::size_t l1 = 0;
    std::size_t l2 = 0;
    std::size_t culled = 0;
};

// CPU/replay implementation of the R2 pack kernel. R3 replaces the producer
// with CUDA-GL interop while preserving this classification contract.
class DronePacker {
public:
    explicit DronePacker(DroneLodConfig config = {});

    void reset(std::size_t capacity);
    [[nodiscard]] std::size_t capacity() const noexcept;

    [[nodiscard]] PackedDroneCounts pack(
        const FrameView& frame,
        const glm::mat4& view_projection,
        glm::vec3 camera_position,
        bool realistic,
        std::span<Instance> l0_output,
        std::span<Instance> l1_output,
        std::span<Instance> l2_output);

private:
    struct Candidate {
        float distance_squared = 0.0F;
        std::size_t index = 0;
    };

    DroneLodConfig config_;
    std::vector<unsigned char> lod_;
    std::vector<Candidate> l0_candidates_;
};

}  // namespace drone::render
