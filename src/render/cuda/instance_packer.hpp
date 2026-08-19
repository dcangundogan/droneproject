#pragma once

#ifdef DRONE_HAS_CUDA

#include "core/backend.hpp"
#include "render/drone_lod.hpp"

#include <cstddef>
#include <memory>

namespace drone::render {

struct CudaDrawLayout {
    static constexpr std::size_t counts = 0;
    static constexpr std::size_t l0_body = 16;
    static constexpr std::size_t l1_body = 36;
    static constexpr std::size_t l0_shadow = 56;
    static constexpr std::size_t l1_shadow = 76;
    static constexpr std::size_t rotors = 96;
    static constexpr std::size_t billboards = 116;
    static constexpr std::size_t bytes = 132;
};

class CudaInstancePacker {
public:
    CudaInstancePacker();
    ~CudaInstancePacker();
    CudaInstancePacker(const CudaInstancePacker&) = delete;
    CudaInstancePacker& operator=(const CudaInstancePacker&) = delete;

    void release() noexcept;
    void reset(unsigned int l0_buffer, unsigned int l1_buffer,
               unsigned int l2_buffer, unsigned int count_buffer,
               std::size_t capacity,
               unsigned int tactical_map_buffer = 0);
    [[nodiscard]] PackedDroneCounts pack(
        DeviceSwarmView state, const float* view_projection_column_major,
        const float* camera_position, bool realistic,
        const DroneLodConfig& config, unsigned int l0_index_count,
        unsigned int l1_index_count, unsigned int rotor_index_count,
        bool update_tactical_map = false);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::render

#endif
