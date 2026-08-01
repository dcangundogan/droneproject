#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace drone::test {

struct TraceField {
    std::string name;
    std::size_t components{};
    std::size_t offset{};
};

class GoldenTrace {
public:
    static GoldenTrace load(const std::filesystem::path& manifest_path);

    [[nodiscard]] std::size_t tick_count() const noexcept { return tick_count_; }
    [[nodiscard]] std::size_t drone_count() const noexcept { return drone_count_; }
    [[nodiscard]] std::size_t stride() const noexcept { return stride_; }
    [[nodiscard]] int seed() const noexcept { return seed_; }
    [[nodiscard]] float control_dt() const noexcept { return control_dt_; }
    [[nodiscard]] float physics_dt() const noexcept { return physics_dt_; }
    [[nodiscard]] const std::string& scenario() const noexcept { return scenario_; }
    [[nodiscard]] const std::vector<TraceField>& fields() const noexcept { return fields_; }
    [[nodiscard]] std::span<const float> drone(std::size_t tick, std::size_t index) const;

private:
    std::size_t tick_count_{};
    std::size_t drone_count_{};
    std::size_t stride_{};
    int seed_{};
    float control_dt_{};
    float physics_dt_{};
    std::string scenario_;
    std::vector<TraceField> fields_;
    std::vector<float> samples_;
};

}  // namespace drone::test
