#pragma once
#include <algorithm>
#include <cstdint>

namespace stackchan::perception {
// A small burst followed by a gap, adjusted from local enqueue pressure.
// The interval survives frame boundaries but never a new UDP connection.
class RtpPacer {
public:
    static constexpr unsigned kBurstPackets = 4;
    static constexpr int64_t kInitialGapUs = 1000;
    static constexpr int64_t kMinGapUs = 500;
    static constexpr int64_t kMaxGapUs = 2000;
    static constexpr int64_t kStepUs = 250;
    static constexpr unsigned kCleanBursts = 8;

    void Reset() { *this = RtpPacer{}; }
    void BeginFrame() {
        // A partial burst is not a clean burst. Retain learned delay.
        sent_ = 0;
        pressured_ = false;
    }
    int64_t GapUs() const { return gap_us_; }
    // Consume the gap only if another packet actually needs sending.
    int64_t BeforePacket() {
        if (sent_ < kBurstPackets) return 0;
        sent_ = 0;
        pressured_ = false;
        return gap_us_;
    }
    void OnPressure() {
        clean_ = 0;
        if (!pressured_) {
            gap_us_ = std::min(kMaxGapUs, gap_us_ + kStepUs);
            pressured_ = true;
        }
    }
    void OnSent() {
        if (++sent_ != kBurstPackets || pressured_) return;
        if (++clean_ == kCleanBursts) {
            gap_us_ = std::max(kMinGapUs, gap_us_ - kStepUs);
            clean_ = 0;
        }
    }
private:
    int64_t gap_us_ = kInitialGapUs;
    unsigned sent_ = 0, clean_ = 0;
    bool pressured_ = false;
};
} // namespace stackchan::perception
