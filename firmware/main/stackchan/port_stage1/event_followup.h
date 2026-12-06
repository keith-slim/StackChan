#pragma once
#include <speech_event_lifecycle.h>
#include "../events/core/event_manager.h"
#include <cstdint>
#include <utility>

namespace stackchan::stage1::voice {
// One bounded dependency lifetime. The UI owns the payload; the event
// manager owns the exact parent result, waiting limits and release.
class EventFollowup {
public:
    enum class Phase : uint8_t { Idle, Parent, Presentation, Request };
    struct Decision {
        bool ready = false;
        const char* ended = nullptr;
    };
    static constexpr uint32_t kParentAdmissionMs = 15000;
    static constexpr uint32_t kParentCompletionMs = 90000;
    static constexpr uint32_t kPresentationMs = 30000;
    static constexpr uint32_t kPauseMs = 2000;
    static constexpr uint32_t kRequestMs = 15000;

    bool Active() const { return phase_ != Phase::Idle; }
    bool NeedsParent() const { return phase_ == Phase::Parent && !parent_; }
    void Select(uint32_t now) {
        Clear();
        phase_ = Phase::Parent;
        since_ = now;
    }
    events::Token ParentToken() const { return parent_token_; }
    bool Attach(SpeechEventReceipt receipt, events::Token parent_token = {}) {
        if (!NeedsParent() || !receipt) return false;
        parent_ = std::move(receipt);
        parent_token_ = parent_token;
        return true;
    }
    bool Clear() {
        const bool was_active = Active();
        phase_ = Phase::Idle;
        parent_.reset();
        parent_token_ = {};
        pause_started_ = false;
        since_ = pause_at_ = 0;
        return was_active;
    }
    Decision Poll(uint32_t now, bool allowed, bool parent_can_start,
                  bool other_speech, bool device_idle, bool caption_visible) {
        if (!Active()) return {};
        if (!allowed) return End("interrupted");
        if (phase_ == Phase::Parent) {
            if (!parent_) {
                if (!parent_can_start || now - since_ >= kParentAdmissionMs)
                    return End("parent_not_started");
                return {};
            }
            const auto result = SpeechResult(parent_);
            if (result == SpeechEventResult::Pending) {
                if (now - since_ >= kParentCompletionMs) return End("parent_timeout");
                return {};
            }
            if (result != SpeechEventResult::Completed) {
                if (result == SpeechEventResult::Canceled) return End("parent_canceled");
                if (result == SpeechEventResult::TimedOut) return End("parent_timeout");
                if (result == SpeechEventResult::Skipped) return End("parent_skipped");
                return End("parent_failed");
            }
            parent_.reset();
            phase_ = Phase::Presentation;
            since_ = now;
            // The busy/idle arguments were sampled before the receipt.
            // Re-sample on the next tick rather than treating a stale
            // parent-busy sample as an unrelated event.
            return {};
        }
        // A different accepted speech is an interruption, not the parent.
        if (other_speech) return End("interrupted");
        if (phase_ == Phase::Request && now - since_ >= kRequestMs)
            return End("request_timeout");
        if (phase_ == Phase::Presentation && now - since_ >= kPresentationMs)
            return End("presentation_timeout");
        // Neither a visible caption nor repeated retries renew the deadline.
        if (!device_idle || caption_visible) {
            pause_started_ = false;
            return {};
        }
        if (!pause_started_) {
            pause_started_ = true;
            pause_at_ = now;
            return {};
        }
        if (now - pause_at_ < kPauseMs) return {};
        if (phase_ == Phase::Presentation) {
            phase_ = Phase::Request;
            since_ = now;
        }
        return {true, nullptr};
    }
private:
    Decision End(const char* reason) { Clear(); return {false, reason}; }
    Phase phase_ = Phase::Idle;
    SpeechEventReceipt parent_;
    events::Token parent_token_{};
    uint32_t since_ = 0, pause_at_ = 0;
    bool pause_started_ = false;
};

struct Activity {
    bool speech_active = false;
    bool scene_pending = false;
    bool followup_pending = false;
    bool AudioReserved() const { return speech_active || scene_pending; }
    bool BlocksIndependent() const { return AudioReserved() || followup_pending; }
};
} // namespace stackchan::stage1::voice
