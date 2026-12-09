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
    void BeginFrame(bool credit_waits = false) {
        // A partial burst is not a clean burst. Retain learned delay.
        sent_ = 0;
        pressured_ = false;
        credit_waits_ = credit_waits;
        credit_us_ = 0;
    }
    // A slow send call or retry wait already gives Wi-Fi time to drain.
    // Count only the part of an API call beyond a normal short enqueue.
    // Keep at most one burst gap of credit; never borrow from another burst.
    void AccountApi(uint32_t elapsed_us) {
        if (elapsed_us > kMinGapUs) AccountWait(elapsed_us - kMinGapUs);
    }
    void AccountWait(uint32_t elapsed_us) {
        if (credit_waits_)
            credit_us_ = std::min(kMaxGapUs, credit_us_ + int64_t(elapsed_us));
    }
    int64_t GapUs() const { return gap_us_; }
    // Consume the gap only if another packet actually needs sending.
    int64_t BeforePacket(uint32_t* credited_us = nullptr) {
        if (sent_ < kBurstPackets) return 0;
        sent_ = 0;
        pressured_ = false;
        const auto used = std::min(gap_us_, credit_us_);
        credit_us_ = 0;
        if (credited_us) *credited_us += static_cast<uint32_t>(used);
        return gap_us_ - used;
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
    bool pressured_ = false, credit_waits_ = false;
    int64_t credit_us_ = 0;
};
} // namespace stackchan::perception
