#pragma once
#include <algorithm>
#include <cstdint>

namespace stackchan::perception {
// Local enqueue feedback: back off within a frame, probe faster only between
// complete frames. Receiver completion is measured separately by RTP logs.
class RtpPacer {
public:
    static constexpr unsigned kMinBurst = 4, kMaxBurst = 16, kBurstStep = 4;
    static constexpr int64_t kInitialGapUs = 1000;
    static constexpr int64_t kMinGapUs = 500, kMaxGapUs = 2000, kStepUs = 250;
    static constexpr unsigned kCleanFrames = 3, kMaxRetryPercent = 1;

    void Reset() { *this = RtpPacer{}; }
    void BeginFrame() {
        sent_ = frame_packets_ = 0;
        pressured_ = false;
    }
    int64_t GapUs() const { return gap_us_; }
    unsigned BurstPackets() const { return burst_; }
    int64_t BeforePacket() {
        if (sent_ < burst_) return 0;
        sent_ = 0;
        pressured_ = false;
        return gap_us_;
    }
    void OnPressure() {
        clean_ = 0;
        if (pressured_) return;
        burst_ = std::max(kMinBurst, burst_ - kBurstStep);
        gap_us_ = std::min(kMaxGapUs, gap_us_ + kStepUs);
        pressured_ = true;
    }
    void OnSent() { ++sent_; ++frame_packets_; }
    void FinishFrame(bool complete, unsigned retries, bool timing_ok) {
        const uint64_t attempts = uint64_t(frame_packets_) + retries;
        if (!complete || !timing_ok || !frame_packets_ ||
            uint64_t(retries)*100 > attempts*kMaxRetryPercent) {
            clean_ = 0;
            return;
        }
        if (++clean_ < kCleanFrames) return;
        clean_ = 0;
        if (burst_ < kMaxBurst) burst_ += kBurstStep;
        else gap_us_ = std::max(kMinGapUs, gap_us_ - kStepUs);
    }
private:
    int64_t gap_us_ = kInitialGapUs;
    unsigned burst_ = kMinBurst, sent_ = 0, frame_packets_ = 0, clean_ = 0;
    bool pressured_ = false;
};
} // namespace stackchan::perception
