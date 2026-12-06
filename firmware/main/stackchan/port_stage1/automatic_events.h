#pragma once
#include "../events/speech/speech_event_base.h"
#include "environment.h"
#include "quiet_mode.h"
#include "stage1_clock.h"
#include "voice_client.h"
#include "weather_changes.h"
#include <application.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>

namespace stackchan::stage1 {
inline bool CancelManagedSpeech(const SpeechEventReceipt& receipt) {
    return Application::GetInstance().CancelAnnouncement(receipt);
}
struct AutomaticEventContext {
    Phase phase;
    uint32_t now;
    bool weather_due;
    bool weather_active;
    bool allow_remark;
};
class WeatherSpeechEvent final : public SpeechEventBase {
public:
    WeatherSpeechEvent() : SpeechEventBase(events::Id(events::EventType::WeatherSpeech), 30) {}
    void ResetTrigger() { changes_ = weather::Changes{}; }
    bool Tick(LifecycleManager& manager, const AutomaticEventContext& context, bool available) {
        if (!context.weather_due) return false;
        const int64_t time_us = esp_timer_get_time();
        changes_.Observe(environment::ReadAppearance(), time_us, context.weather_active);
        if (!available || !changes_.Ready(time_us)) return false;
        const auto* config = voice::Current();
        events::Token accepted;
        if (!config || !Offer(manager, context.now, [&](SpeechEventReceipt& receipt, events::Token token) {
            return voice::RequestWithReceipt(*config, "weather_change", changes_.Text(), receipt, false, token);
        }, nullptr, {}, &accepted, CancelManagedSpeech)) return false;
        changes_.Accepted(time_us);
        ESP_LOGI("STAGE1", "[WEATHER_CHANGE] phase=requested managed_id=%lu transport=monologue text=%s",
                 static_cast<unsigned long>(accepted.generation), changes_.Text());
        return true;
    }
private:
    weather::Changes changes_;
};
class ConversationRemarkEvent final : public SpeechEventBase {
public:
    ConversationRemarkEvent() : SpeechEventBase(events::Id(events::EventType::ConversationRemark), 20) {}
    bool Tick(LifecycleManager& manager, const AutomaticEventContext& context, bool available) {
        if (!context.allow_remark) return false;
        const auto* config = voice::Current();
        const auto session = Application::GetInstance().TakeDueConversationRemark(
            available && Available(manager), quiet_mode::Active());
        constexpr unsigned kChancePercent = 20;
        return !session.empty() && config && config->monologue_enabled &&
               esp_random() % 100 < kChancePercent && Offer(manager, context.now, [&](SpeechEventReceipt& receipt, events::Token token) {
                   return voice::RequestWithReceipt(*config, "conversation_remark", session.c_str(), receipt, false, token);
               }, nullptr, {}, nullptr, CancelManagedSpeech);
    }
};
class MonologueEvent final : public SpeechEventBase {
public:
    MonologueEvent() : SpeechEventBase(events::Id(events::EventType::Monologue), 10) {}
    bool Tick(LifecycleManager& manager, const AutomaticEventContext& context, bool available) {
        const auto* config = voice::Current();
        if (!config || !voice::PollMonologue(*config, context.phase, available && Available(manager), context.now)) return false;
        const bool accepted = Offer(manager, context.now, [&](SpeechEventReceipt& receipt, events::Token token) {
            return voice::RequestDueMonologue(*config, context.now, &receipt, token);
        }, nullptr, {}, nullptr, CancelManagedSpeech);
        if (!Started()) voice::PollMonologue(*config, context.phase, false, context.now);
        return accepted;
    }
};

// Trigger evaluation is deliberately ordered as before. Every trigger is
// evaluated even if blocked, but execution and ownership use the shared core.
class AutomaticEvents {
public:
    explicit AutomaticEvents(LifecycleManager& manager) : manager_(manager) {}
    bool Initialize() {
        if (!registered_) registered_ = manager_.Register(weather_) && manager_.Register(remark_) && manager_.Register(monologue_);
        return registered_;
    }
    void Reset() { weather_.ResetTrigger(); }
    bool Tick(const AutomaticEventContext& context, bool available) {
        const bool weather = weather_.Tick(manager_, context, available);
        const bool remark = remark_.Tick(manager_, context, available && !weather);
        const bool monologue = monologue_.Tick(manager_, context, available && !weather && !remark);
        return weather || remark || monologue;
    }
private:
    LifecycleManager& manager_;
    WeatherSpeechEvent weather_;
    ConversationRemarkEvent remark_;
    MonologueEvent monologue_;
    bool registered_ = false;
};
} // namespace stackchan::stage1
