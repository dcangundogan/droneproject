#pragma once

#include <cstddef>

namespace drone::test {

void begin_allocation_probe() noexcept;
[[nodiscard]] std::size_t end_allocation_probe() noexcept;
void note_allocation() noexcept;

}  // namespace drone::test
