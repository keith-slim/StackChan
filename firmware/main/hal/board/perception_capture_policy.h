#pragma once
#include <cstdint>
#include <stackchan/port_stage1/perception_mailbox.h>

namespace stackchan::perception_capture {
// CoreS3 DVP requests one MMAP buffer. Following a successful capture,
// its next queued image cannot precede the previous capture's start.
// Reserve half of the existing freshness budget for processing/transport.
inline constexpr int64_t kReuseWindowUs =
    int64_t(stage1::kPerceptionMaxAgeMs) * 1000 / 2;
struct Plan {
    int discard;
    int64_t image_started_us;
};
constexpr Plan Choose(int64_t now, int64_t previous_capture_us) {
    if (previous_capture_us >= 0 && now > previous_capture_us &&
        now - previous_capture_us <= kReuseWindowUs) {
        return {0, previous_capture_us};
    }
    return {1, now};
}
} // namespace stackchan::perception_capture
