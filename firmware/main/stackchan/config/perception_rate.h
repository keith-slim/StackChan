#pragma once
#include <cstdint>
#include <cstddef>

namespace stackchan::perception_rate {
inline constexpr int kMinFps = 4;
inline constexpr int kMaxFps = 20;
inline constexpr int kDefaultFps = 10;
// Preserve at least the previous 750ms result lifetime at the highest
// allowed capture rate, with headroom for timing jitter.
inline constexpr std::size_t kContextCount = 20;
constexpr bool Valid(int fps) { return fps >= kMinFps && fps <= kMaxFps; }
constexpr int64_t IntervalUs(int fps) {
    const int safe = Valid(fps) ? fps : kDefaultFps;
    return (1000000LL + safe - 1) / safe;
}
constexpr bool Due(int64_t now, int64_t last, int fps) {
    return last < 0 || now - last >= IntervalUs(fps);
}
} // namespace stackchan::perception_rate
