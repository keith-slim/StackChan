#pragma once
#include "../core/event_manager.h"
#include "../../event_timer.h"
#include "../../port_stage1/stage1_clock.h"
#include <atomic>

namespace stackchan::stage1 {
// The request is an admission event, not a second sleep state machine.
// Clock continues to own the actual sleep sequence. External tasks publish
// one replaceable deadline; the Stage1 owner alone admits/cancels it.
class ManualSleepEvent final : public events::EventBase {
public:
    static constexpr events::Type kType = events::Id(events::EventType::ManualSleep);
    static constexpr uint32_t kWaitMs = 60001;
    using Manager = events::EventManager<events::kEventCapacity>;

    explicit ManualSleepEvent(Manager& manager) : manager_(manager) {}
    bool Initialize() {
        if (!registered_) registered_ = manager_.Register(*this);
        return registered_;
    }
    void Publish(uint32_t now) {
        request_.store(event_timer::Next(now, kWaitMs));
    }
    bool Pending() const {
        return request_.load() != 0 || admitted_pending_.load();
    }
    void Reset(uint32_t now) {
        request_.store(0);
        if (token_) manager_.Cancel(token_, now);
        token_ = {};
        admitted_pending_.store(false);
    }
    // Run before any conversation/gesture early return. A request that
    // expires cannot continue to block the independent nap/theatre timers.
    bool Service(uint32_t now) {
        if (request_.load() != 0) admitted_pending_.store(true);
        const uint32_t deadline = request_.exchange(0);
        if (deadline) {
            if (token_) manager_.Cancel(token_, now);
            token_ = manager_.Request(kType, deadline - kWaitMs);
        }
        manager_.Service(now);
        admitted_pending_.store(static_cast<bool>(token_) && manager_.Status(kType) != events::State::Idle);
        if (token_ && manager_.Status(kType) == events::State::Idle) {
            const bool expired = manager_.LastResult(token_) == events::Result::TimedOut;
            token_ = {};
            return expired;
        }
        return false;
    }
    bool TryStart(Clock& clock, uint32_t now, uint16_t minute, bool valid, bool eligible) {
        if (!token_ || !eligible || !valid) return false;
        clock_ = &clock;
        minute_ = minute;
        valid_ = valid;
        manager_.Dispatch(now);
        clock_ = nullptr;
        if (manager_.Status(kType) != events::State::Idle) return false;
        const bool accepted = manager_.LastResult(token_) == events::Result::Completed;
        token_ = {};
        admitted_pending_.store(false);
        return accepted;
    }
    events::Descriptor Describe() const override { return {kType, 1, 0, kWaitMs, 0}; }
    bool CanStart(const events::Context&) const override { return clock_ && valid_ && minute_ < 1440; }
    events::Result OnStart(const events::Context& context) override {
        return clock_->RequestSleep(context.now, minute_, valid_)
            ? events::Result::Completed : events::Result::Failed;
    }
    events::Result OnUpdate(const events::Context&) override { return events::Result::Completed; }
    bool OnStop(const events::Context&, events::Result) override { return true; }
private:
    Manager& manager_;
    std::atomic<uint32_t> request_{0};
    std::atomic<bool> admitted_pending_{false};
    events::Token token_{};
    Clock* clock_ = nullptr; // valid only during owner-task Dispatch
    uint16_t minute_ = 0;
    bool valid_ = false, registered_ = false;
};
} // namespace stackchan::stage1
