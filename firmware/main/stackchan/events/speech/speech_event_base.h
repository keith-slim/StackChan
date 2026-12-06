#pragma once
#include "../core/event_manager.h"
#include <speech_event_lifecycle.h>
#include <type_traits>

namespace stackchan::stage1 {
using LifecycleManager = events::EventManager<events::kEventCapacity>;

// One logical lifecycle for accepted speech, regardless of the trigger.
// Application still owns the real transport, decoder, and cancellation.
class SpeechEventBase : public events::EventBase {
public:
    using CancelHandler = bool (*)(const SpeechEventReceipt&);
    static constexpr auto kResources = events::Mask(events::Resource::AudioOutput) |
        events::Mask(events::Resource::LiveSession);
    SpeechEventBase(events::Type type, uint8_t priority) : type_(type), priority_(priority) {}
    events::Descriptor Describe() const override { return {type_, priority_, kResources, 1, 0}; }
    bool CanStart(const events::Context&) const override { return submit_ != nullptr; }
    events::Result OnStart(const events::Context& context) override {
        receipt_.reset();
        cancel_sent_ = false;
        started_ = true;
        accepted_ = submit_(payload_, receipt_, context.token) && static_cast<bool>(receipt_);
        return accepted_ ? events::Result::Running : events::Result::Failed;
    }
    events::Result OnUpdate(const events::Context&) override {
        switch (SpeechResult(receipt_)) {
        case SpeechEventResult::Pending: return events::Result::Running;
        case SpeechEventResult::Completed: return events::Result::Completed;
        case SpeechEventResult::Canceled: return events::Result::Canceled;
        case SpeechEventResult::TimedOut: return events::Result::TimedOut;
        case SpeechEventResult::Skipped: return events::Result::Skipped;
        default: return events::Result::Failed;
        }
    }
    bool OnStop(const events::Context&, events::Result result) override {
        if (SpeechResult(receipt_) == SpeechEventResult::Pending) {
            // A full main-task queue may reject this request. Retry without
            // releasing ownership until the exact transport receipt is terminal.
            if (!cancel_sent_ && cancel_ &&
                (result == events::Result::Canceled || result == events::Result::TimedOut))
                cancel_sent_ = cancel_(receipt_);
            return false;
        }
        receipt_.reset();
        cancel_ = nullptr;
        return true;
    }
    bool Available(const LifecycleManager& manager) const {
        return manager.Status(type_) == events::State::Idle && manager.ResourcesAvailable(kResources);
    }
    bool Started() const { return started_; }

    // Synchronous admission only: the caller's text and config can be stack
    // locals. The transport copies the payload on acceptance. The callback
    // pointer is cleared before return; only the receipt survives.
    template<class Submit>
    bool Offer(LifecycleManager& manager, uint32_t now, Submit submit,
               SpeechEventReceipt* external_receipt = nullptr,
               events::Token parent = {}, events::Token* accepted_token = nullptr,
               CancelHandler cancel = nullptr, events::Dependency dependency = events::Dependency::AfterSuccess) {
        if (external_receipt) external_receipt->reset();
        if (accepted_token) *accepted_token = {};
        started_ = accepted_ = false;
        if (!Available(manager)) return false;
        cancel_ = cancel;
        payload_ = &submit;
        submit_ = [](void* payload, SpeechEventReceipt& receipt, events::Token token) {
            if constexpr (std::is_invocable_r_v<bool, Submit&, SpeechEventReceipt&, events::Token>)
                return (*static_cast<Submit*>(payload))(receipt, token);
            else return (*static_cast<Submit*>(payload))(receipt);
        };
        const auto token = manager.Request(type_, now, parent, dependency);
        if (token) manager.Dispatch(now);
        if (external_receipt && accepted_) *external_receipt = receipt_;
        if (accepted_token && accepted_) *accepted_token = token;
        submit_ = nullptr;
        payload_ = nullptr;
        if (token && manager.Status(type_) == events::State::Pending) manager.Cancel(token, now);
        return accepted_;
    }
private:
    events::Type type_;
    uint8_t priority_;
    bool (*submit_)(void*, SpeechEventReceipt&, events::Token) = nullptr;
    void* payload_ = nullptr;
    SpeechEventReceipt receipt_;
    CancelHandler cancel_ = nullptr;
    bool cancel_sent_ = false;
    bool started_ = false, accepted_ = false;
};

class GreetingEvent final : public SpeechEventBase {
public: GreetingEvent() : SpeechEventBase(events::Id(events::EventType::Greeting), 40) {}
};
class SleepTalkEvent final : public SpeechEventBase {
public: SleepTalkEvent() : SpeechEventBase(events::Id(events::EventType::SleepTalk), 40) {}
};
class SnoreEvent final : public SpeechEventBase {
public: SnoreEvent() : SpeechEventBase(events::Id(events::EventType::Snore), 30) {}
};
class DreamRemarkEvent final : public SpeechEventBase {
public: DreamRemarkEvent() : SpeechEventBase(events::Id(events::EventType::DreamRemark), 40) {}
};
class DrowsyReplyEvent final : public SpeechEventBase {
public: DrowsyReplyEvent() : SpeechEventBase(events::Id(events::EventType::DrowsyReply), 40) {}
};
class VoiceTestEvent final : public SpeechEventBase {
public: VoiceTestEvent() : SpeechEventBase(events::Id(events::EventType::VoiceTest), 40) {}
};
} // namespace stackchan::stage1
