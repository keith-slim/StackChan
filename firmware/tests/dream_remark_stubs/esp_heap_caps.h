#pragma once
#include <cassert>
#include <cstdlib>
#include <cstdint>
inline constexpr uint32_t MALLOC_CAP_SPIRAM = 1, MALLOC_CAP_8BIT = 2;
inline unsigned psram_allocations = 0;
inline bool fail_psram_allocation = false;
inline void* heap_caps_calloc(size_t count, size_t size, uint32_t caps) {
    assert(caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (fail_psram_allocation) return nullptr;
    void* p = std::calloc(count, size);
    if (p) ++psram_allocations;
    return p;
}
inline void heap_caps_free(void* p) { if (p) { assert(psram_allocations); --psram_allocations; std::free(p); } }
