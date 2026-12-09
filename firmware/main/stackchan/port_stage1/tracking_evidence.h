#pragma once
#include <cstdint>

namespace stackchan::stage1 {
// The old 250ms JPEG loop required 3 central, 4 missing, or 12 missing
// frames. Preserve the observed spans, not the number of network replies.
inline constexpr uint32_t kFaceCenterHoldMs = 500;
inline constexpr uint32_t kFaceFallbackMs = 750;
inline constexpr uint32_t kPersonLossMs = 750;
inline constexpr uint32_t kFaceResetMs = 2750;

class EvidenceWindow {
public:
    void Reset() { *this = {}; }
    void Observe(uint32_t captured, uint32_t max_gap_ms) {
        if (!active_ || static_cast<int32_t>(captured-last_) < 0 ||
            captured-last_ > max_gap_ms) {
            active_ = true;
            since_ = last_ = captured;
            multiple_ = false;
        } else if (captured != last_) {
            last_ = captured;
            multiple_ = true;
        }
    }
    bool Reached(uint32_t span_ms) const {
        return active_ && multiple_ && last_-since_ >= span_ms;
    }
private:
    uint32_t since_ = 0, last_ = 0;
    bool active_ = false, multiple_ = false;
};
} // namespace stackchan::stage1
