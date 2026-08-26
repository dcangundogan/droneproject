#pragma once

#include "core/state.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>

namespace drone {
namespace detail {

struct Uint128 {
    std::uint64_t high;
    std::uint64_t low;
};

inline std::uint64_t multiply_high(std::uint64_t lhs, std::uint64_t rhs) {
    const std::uint64_t lhs_low = static_cast<std::uint32_t>(lhs);
    const std::uint64_t lhs_high = lhs >> 32U;
    const std::uint64_t rhs_low = static_cast<std::uint32_t>(rhs);
    const std::uint64_t rhs_high = rhs >> 32U;
    const std::uint64_t low_product = lhs_low * rhs_low;
    const std::uint64_t cross_a = lhs_low * rhs_high;
    const std::uint64_t cross_b = lhs_high * rhs_low;
    const std::uint64_t carry = (low_product >> 32U) +
        static_cast<std::uint32_t>(cross_a) +
        static_cast<std::uint32_t>(cross_b);
    return lhs_high * rhs_high + (cross_a >> 32U) +
        (cross_b >> 32U) + (carry >> 32U);
}

inline Uint128 multiply(Uint128 lhs, Uint128 rhs) {
    return {
        multiply_high(lhs.low, rhs.low) + lhs.low * rhs.high +
            lhs.high * rhs.low,
        lhs.low * rhs.low,
    };
}

inline Uint128 add(Uint128 lhs, Uint128 rhs) {
    const std::uint64_t low = lhs.low + rhs.low;
    return {lhs.high + rhs.high + (low < lhs.low ? 1U : 0U), low};
}

class NumpyPcg64Seed42 {
public:
    std::uint64_t next() {
        state_ = add(multiply(state_, multiplier_), increment_);
        const std::uint64_t xorshifted = state_.high ^ state_.low;
        return std::rotr(xorshifted, static_cast<int>(state_.high >> 58U));
    }

    float uniform(float lower, float upper) {
        constexpr double inverse_53 = 1.0 / 9007199254740992.0;
        const double unit = static_cast<double>(next() >> 11U) * inverse_53;
        return static_cast<float>(
            static_cast<double>(lower) +
            static_cast<double>(upper - lower) * unit
        );
    }

private:
    Uint128 state_{0xcea44f6798798f2aULL, 0xacbc7c9d68860ac8ULL};
    static constexpr Uint128 increment_{
        0xfa505436c9a8416eULL, 0x66caf2e28d25abffULL
    };
    static constexpr Uint128 multiplier_{
        0x2360ed051fc65da4ULL, 0x4385df649fccf645ULL
    };
};

class SplitMix64 {
public:
    explicit SplitMix64(std::uint64_t seed) : state_(seed) {}

    std::uint64_t next() noexcept {
        std::uint64_t value = (state_ += 0x9e3779b97f4a7c15ULL);
        value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
        value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
        return value ^ (value >> 31U);
    }

    float uniform(float lower, float upper) noexcept {
        constexpr double inverse_53 = 1.0 / 9007199254740992.0;
        const double unit = static_cast<double>(next() >> 11U) * inverse_53;
        return static_cast<float>(
            static_cast<double>(lower) +
            static_cast<double>(upper - lower) * unit);
    }

private:
    std::uint64_t state_;
};

template <typename Generator>
inline void initialize_benchmark_workload_with(
    SwarmState& state, Generator& generator) {
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.x[i] = generator.uniform(-50.0F, 50.0F);
        state.y[i] = generator.uniform(-50.0F, 50.0F);
        state.z[i] = generator.uniform(-50.0F, 50.0F);
    }
    for (std::size_t i = 0; i < state.size(); ++i) {
        state.vx[i] = generator.uniform(-1.0F, 1.0F);
        state.vy[i] = generator.uniform(-1.0F, 1.0F);
        state.vz[i] = generator.uniform(-1.0F, 1.0F);
        state.battery[i] = 100.0F;
        state.health[i] = 100.0F;
        state.armed[i] = 1U;
    }
}

}  // namespace detail

inline void initialize_benchmark_workload(
    SwarmState& state, std::uint64_t seed = 42U) {
    if (seed == 42U) {
        detail::NumpyPcg64Seed42 generator;
        detail::initialize_benchmark_workload_with(state, generator);
    } else {
        detail::SplitMix64 generator(seed);
        detail::initialize_benchmark_workload_with(state, generator);
    }
}

}  // namespace drone
