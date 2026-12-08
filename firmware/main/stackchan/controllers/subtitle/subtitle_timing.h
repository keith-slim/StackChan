#pragma once
#include <algorithm>
#include <cstdint>
#include <string_view>

namespace stackchan::stage1::subtitle_timing {
// S3 generated-text estimate: 100 ms per Unicode character, at least 333 ms.
// Deadlines advance from the planned position, never the late display time.
inline uint32_t GeneratedPageDurationMs(std::string_view text) {
    uint32_t chars = 0;
    for (unsigned char c : text) {
        if ((c & 0xc0) != 0x80) ++chars;
    }
    return std::max<uint32_t>(333u, chars * 100u);
}
inline bool Due(uint32_t played_ms, uint32_t deadline_ms) {
    return static_cast<int32_t>(played_ms - deadline_ms) >= 0;
}
inline uint32_t NextGeneratedDeadline(uint32_t deadline_ms, std::string_view text) {
    return deadline_ms + GeneratedPageDurationMs(text);
}
} // namespace stackchan::stage1::subtitle_timing
