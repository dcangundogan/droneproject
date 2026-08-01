#pragma once

#include <cstddef>
#include <limits>
#include <new>
#include <type_traits>
#include <vector>

namespace drone {

template <typename T, std::size_t Alignment>
class AlignedAllocator {
public:
    static_assert(Alignment >= alignof(T));
    using value_type = T;
    using size_type = std::size_t;
    using difference_type = std::ptrdiff_t;

    template <typename U>
    struct rebind {
        using other = AlignedAllocator<U, Alignment>;
    };

    constexpr AlignedAllocator() noexcept = default;

    template <typename U>
    constexpr AlignedAllocator(const AlignedAllocator<U, Alignment>&) noexcept {}

    [[nodiscard]] T* allocate(std::size_t count) {
        if (count > std::numeric_limits<std::size_t>::max() / sizeof(T)) {
            throw std::bad_array_new_length();
        }
        return static_cast<T*>(
            ::operator new[](count * sizeof(T), std::align_val_t{Alignment})
        );
    }

    void deallocate(T* pointer, std::size_t) noexcept {
        ::operator delete[](pointer, std::align_val_t{Alignment});
    }
};

template <typename T, typename U, std::size_t Alignment>
constexpr bool operator==(
    const AlignedAllocator<T, Alignment>&,
    const AlignedAllocator<U, Alignment>&
) noexcept {
    return true;
}

template <typename T>
using StateBuffer = std::vector<T, AlignedAllocator<T, 32>>;

struct SwarmState {
    StateBuffer<float> x;
    StateBuffer<float> y;
    StateBuffer<float> z;
    StateBuffer<float> vx;
    StateBuffer<float> vy;
    StateBuffer<float> vz;
    StateBuffer<float> roll;
    StateBuffer<float> pitch;
    StateBuffer<float> yaw;
    StateBuffer<float> motor_0;
    StateBuffer<float> motor_1;
    StateBuffer<float> motor_2;
    StateBuffer<float> motor_3;
    StateBuffer<float> target_x;
    StateBuffer<float> target_y;
    StateBuffer<float> target_z;
    StateBuffer<float> battery;
    StateBuffer<float> health;
    StateBuffer<unsigned char> armed;
    StateBuffer<unsigned char> crashed;

    void resize(std::size_t count) {
        x.resize(count);
        y.resize(count);
        z.resize(count);
        vx.resize(count);
        vy.resize(count);
        vz.resize(count);
        roll.resize(count);
        pitch.resize(count);
        yaw.resize(count);
        motor_0.resize(count);
        motor_1.resize(count);
        motor_2.resize(count);
        motor_3.resize(count);
        target_x.resize(count);
        target_y.resize(count);
        target_z.resize(count);
        battery.resize(count);
        health.resize(count);
        armed.resize(count);
        crashed.resize(count);
    }

    [[nodiscard]] std::size_t size() const noexcept { return x.size(); }
};

}  // namespace drone
