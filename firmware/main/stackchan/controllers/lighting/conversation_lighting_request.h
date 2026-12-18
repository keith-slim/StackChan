#pragma once
#include <cstdint>

namespace stackchan::stage1 {

// One latest visual request, serviced by the existing LVGL-locked update.
// No queued stale colours, extra timer/task, or allocation.
class ConversationLightingRequest {
public:
    struct Color {
        uint8_t red, green, blue;
        bool random;
    };
    enum class Result { None, Applied, Deferred, Recovered };
    static constexpr uint32_t kRetryMs = 100;

    void Submit(Color color, uint32_t now) {
        color_ = color;
        requested_at_ = now;
        pending_ = true;
        attempted_ = false;
    }

    template<class Apply>
    Result Try(uint32_t now, Apply&& apply) {
        if (!pending_ || (attempted_ && now - last_attempt_ < kRetryMs))
            return Result::None;
        const bool retry = attempted_;
        attempted_ = true;
        last_attempt_ = now;
        if (apply(color_)) {
            pending_ = false;
            return retry ? Result::Recovered : Result::Applied;
        }
        // Log the first failure, not every periodic retry.
        return retry ? Result::None : Result::Deferred;
    }

    bool Cancel() {
        const bool was_pending = pending_;
        pending_ = attempted_ = false;
        return was_pending;
    }
    bool Pending() const { return pending_; }
    Color Requested() const { return color_; }
    uint32_t Age(uint32_t now) const { return now - requested_at_; }

private:
    Color color_{0, 0, 0, false};
    uint32_t requested_at_ = 0, last_attempt_ = 0;
    bool pending_ = false, attempted_ = false;
};

} // namespace stackchan::stage1
