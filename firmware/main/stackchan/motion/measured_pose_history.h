#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

namespace stackchan::motion {
// Measured feedback only, decimated to bound RAM and CPU use. The caller
// holds the existing servo state mutex. No additional UART transaction.
class MeasuredPoseHistory {
public:
    static constexpr unsigned kCapacity = 32;
    static constexpr uint32_t kMinSampleMs = 40, kMaxBracketMs = 150;
    void Reset() { next_=count_=0; }
    void Record(uint32_t at, int angle) {
        if (angle < -32768 || angle > 32767) return;
        if (count_) {
            const unsigned last=(next_+kCapacity-1)%kCapacity;
            const int32_t gap=static_cast<int32_t>(at-times_[last]);
            if (gap<0) Reset();
            else if (gap==0) { angles_[last]=static_cast<int16_t>(angle); return; }
            else if (static_cast<uint32_t>(gap)<kMinSampleMs) return;
        }
        times_[next_]=at;
        angles_[next_]=static_cast<int16_t>(angle);
        next_=(next_+1)%kCapacity;
        if (count_<kCapacity) ++count_;
    }
    bool At(uint32_t at, int& angle) const {
        int later=-1;
        for (unsigned i=0;i<count_;++i) {
            const unsigned index=(next_+kCapacity-1-i)%kCapacity;
            const int32_t elapsed=static_cast<int32_t>(at-times_[index]);
            if (!elapsed) { angle=angles_[index]; return true; }
            if (elapsed<0) { later=static_cast<int>(index); continue; }
            if (later<0) return false; // no extrapolation
            const uint32_t span=times_[later]-times_[index];
            if (!span || span>kMaxBracketMs || static_cast<uint32_t>(elapsed)>span) return false;
            angle=angles_[index]+(static_cast<int>(angles_[later])-angles_[index])*elapsed/
                static_cast<int>(span);
            return true;
        }
        return false;
    }
private:
    std::array<uint32_t,kCapacity> times_{};
    std::array<int16_t,kCapacity> angles_{};
    unsigned next_=0,count_=0;
};

// Remove only movement already made toward the observation. Neither reverse
// nor amplify a correction using an approximate image/feedback timestamp.
constexpr int RemainingCorrection(int delta, int image_angle, int actual) {
    const int travel=actual-image_angle;
    if (delta>0 && travel>0) return std::max(0,delta-travel);
    if (delta<0 && travel<0) return std::min(0,delta-travel);
    return delta;
}
} // namespace stackchan::motion
