#pragma once
#include <cstdint>
#include <stackchan/port_stage1/perception_mailbox.h>

namespace stackchan::perception_capture {
// Single-buffer copy fallback: following a successful capture its next
// queued image cannot precede the previous capture's start.
// Reserve half of the existing freshness budget for processing/transport.
inline constexpr int64_t kReuseWindowUs =
    int64_t(stage1::kPerceptionMaxAgeMs) * 1000 / 2;
struct Plan {
    int discard;
    int64_t image_started_us;
};
constexpr Plan Choose(int64_t now, int64_t previous_capture_us,
                      uint32_t max_age_ms = stage1::kPerceptionMaxAgeMs) {
    const int64_t window = max_age_ms == stage1::kPerceptionVgaMaxAgeMs
        ? int64_t(stage1::kPerceptionVgaMaxAgeMs) * 1000 / 2 : kReuseWindowUs;
    if (previous_capture_us >= 0 && now > previous_capture_us &&
        now - previous_capture_us <= window) {
        return {0, previous_capture_us};
    }
    return {1, now};
}
// Use only a short, bounded DVP interval. In particular, never skip a
// discard merely to increase FPS if the queued MJPEG image is old.
inline constexpr int64_t kMaxPoseWindowUs = 150000;
constexpr bool RecentQueue(int64_t now, int64_t queued_us) {
    return queued_us >= 0 && now >= queued_us && now-queued_us <= kMaxPoseWindowUs;
}
constexpr int64_t PoseTime(int64_t queued_us, int64_t dequeued_us) {
    // DQBUF is the latest possible acquisition boundary, not exposure time.
    // Compensation removes only motion after that conservative boundary.
    return RecentQueue(dequeued_us,queued_us) ? dequeued_us : -1;
}
// Owner-task only: transient DQBUF/freshness failures may retry a loan.
// A failed QBUF is not transient: preserve the driver's idle-only recovery.
class LoanRetry {
public:
    static constexpr int64_t kInitialUs=2000000;
    static constexpr int64_t kMaxUs=16000000;
    constexpr bool Waiting() const { return retry_us_>=0; }
    constexpr bool ProbeDue(int64_t now) const {
        return !blocked_ && Waiting() && now>=retry_us_;
    }
    constexpr bool Allow(int64_t now) const {
        return !blocked_ && (!Waiting() || ProbeDue(now));
    }
    constexpr int64_t Failed(int64_t now) {
        if(blocked_) return 0;
        const auto delay=delay_us_;
        retry_us_=now+delay;
        if(delay_us_<kMaxUs) delay_us_*=2;
        return delay;
    }
    constexpr void Block() { blocked_=true; retry_us_=-1; }
    // Confirm recovery only when an actual loan has been returned safely.
    constexpr bool Returned() {
        if(blocked_) return false;
        const bool recovered=Waiting();
        *this={};
        return recovered;
    }
private:
    int64_t retry_us_=-1, delay_us_=kInitialUs;
    bool blocked_=false;
};
} // namespace stackchan::perception_capture
