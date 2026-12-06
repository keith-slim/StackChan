#pragma once
#include "../../event_timer.h"
#include <cstdint>

namespace stackchan::events {
// Shared monotonic timing policy. Existing Clock/NapSchedule remain the
// owners of their own daily, random and probability-based scheduling.
class EventScheduler {
public:
    static bool Expired(uint32_t now, uint32_t since, uint32_t duration) {
        return duration && now - since >= duration;
    }
    class Deadline {
    public:
        bool Armed() const { return due_ != 0; }
        bool Due(uint32_t now) const { return event_timer::Due(due_, now); }
        void Arm(uint32_t now, uint32_t delay) { due_ = event_timer::Next(now, delay); }
        void Clear() { due_ = 0; }
        template<class Delay>
        bool DiscardDue(uint32_t now, Delay delay) { return event_timer::DiscardDue(due_, now, delay); }
        uint32_t Remaining(uint32_t now) const {
            return Armed() && static_cast<int32_t>(due_ - now) > 0 ? due_ - now : 0;
        }
    private:
        uint32_t due_ = 0;
    };
    class PausableInterval {
    public:
        bool Armed() const { return deadline_.Armed(); }
        bool Due(uint32_t now) const { return deadline_.Due(now); }
        void Arm(uint32_t now, uint32_t delay) { deadline_.Arm(now, delay); }
        void Clear() { deadline_.Clear(); remaining_ = 0; paused_ = false; }
        template<class Delay>
        void Pause(uint32_t now, Delay delay_if_unarmed) {
            if (paused_) return;
            const uint32_t left = deadline_.Remaining(now);
            remaining_ = deadline_.Armed() ? (left ? left : 1U) : delay_if_unarmed();
            paused_ = true;
        }
        void Resume(uint32_t now) {
            if (!paused_) return;
            deadline_.Arm(now, remaining_);
            paused_ = false;
        }
        bool Paused() const { return paused_; }
    private:
        Deadline deadline_;
        uint32_t remaining_ = 0;
        bool paused_ = false;
    };
};
} // namespace stackchan::events
