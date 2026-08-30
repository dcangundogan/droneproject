#include "support/allocation_probe.hpp"

#include <atomic>
#include <cstdlib>
#include <new>

#if defined(_WIN32)
#include <malloc.h>
#endif

namespace {

std::atomic_bool probe_active = false;
std::atomic_size_t allocation_count = 0;

void* allocate_unaligned(std::size_t size) {
    drone::test::note_allocation();
    if (void* memory = std::malloc(size == 0U ? 1U : size)) {
        return memory;
    }
    throw std::bad_alloc();
}

void* allocate_aligned(std::size_t size, std::size_t alignment) {
    drone::test::note_allocation();
#if defined(_WIN32)
    void* memory = _aligned_malloc(size == 0U ? 1U : size, alignment);
#else
    const std::size_t adjusted = ((size == 0U ? 1U : size) + alignment - 1U) /
        alignment * alignment;
    void* memory = std::aligned_alloc(alignment, adjusted);
#endif
    if (memory != nullptr) {
        return memory;
    }
    throw std::bad_alloc();
}

// The nothrow family must be overridden too. libstdc++ allocates
// std::_Temporary_buffer -- used by std::stable_sort -- through nothrow
// operator new and releases it through sized operator delete. Overriding only
// the throwing family left those allocations invisible to the probe and paired
// a real operator new with this file's free(), which AddressSanitizer reports
// as an alloc-dealloc mismatch.
void* allocate_unaligned_nothrow(std::size_t size) noexcept {
    drone::test::note_allocation();
    return std::malloc(size == 0U ? 1U : size);
}

void* allocate_aligned_nothrow(std::size_t size, std::size_t alignment) noexcept {
    drone::test::note_allocation();
#if defined(_WIN32)
    return _aligned_malloc(size == 0U ? 1U : size, alignment);
#else
    const std::size_t adjusted = ((size == 0U ? 1U : size) + alignment - 1U) /
        alignment * alignment;
    return std::aligned_alloc(alignment, adjusted);
#endif
}

void free_aligned(void* memory) noexcept {
#if defined(_WIN32)
    _aligned_free(memory);
#else
    std::free(memory);
#endif
}

}  // namespace

namespace drone::test {

void begin_allocation_probe() noexcept {
    allocation_count.store(0, std::memory_order_relaxed);
    probe_active.store(true, std::memory_order_release);
}

std::size_t end_allocation_probe() noexcept {
    probe_active.store(false, std::memory_order_release);
    return allocation_count.load(std::memory_order_relaxed);
}

void note_allocation() noexcept {
    if (probe_active.load(std::memory_order_acquire)) {
        allocation_count.fetch_add(1, std::memory_order_relaxed);
    }
}

}  // namespace drone::test

void* operator new(std::size_t size) { return allocate_unaligned(size); }
void* operator new[](std::size_t size) { return allocate_unaligned(size); }
void* operator new(std::size_t size, std::align_val_t alignment) {
    return allocate_aligned(size, static_cast<std::size_t>(alignment));
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
    return allocate_aligned(size, static_cast<std::size_t>(alignment));
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return allocate_unaligned_nothrow(size);
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return allocate_unaligned_nothrow(size);
}
void* operator new(
    std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return allocate_aligned_nothrow(size, static_cast<std::size_t>(alignment));
}
void* operator new[](
    std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return allocate_aligned_nothrow(size, static_cast<std::size_t>(alignment));
}

void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete[](void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete[](void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete(void* memory, std::align_val_t) noexcept { free_aligned(memory); }
void operator delete[](void* memory, std::align_val_t) noexcept { free_aligned(memory); }
void operator delete(void* memory, std::size_t, std::align_val_t) noexcept {
    free_aligned(memory);
}
void operator delete[](void* memory, std::size_t, std::align_val_t) noexcept {
    free_aligned(memory);
}
void operator delete(void* memory, const std::nothrow_t&) noexcept {
    std::free(memory);
}
void operator delete[](void* memory, const std::nothrow_t&) noexcept {
    std::free(memory);
}
void operator delete(
    void* memory, std::align_val_t, const std::nothrow_t&) noexcept {
    free_aligned(memory);
}
void operator delete[](
    void* memory, std::align_val_t, const std::nothrow_t&) noexcept {
    free_aligned(memory);
}
