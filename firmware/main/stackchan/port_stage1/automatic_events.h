#pragma once
#include "event_manager.h"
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
struct AutomaticEventContext {
    Phase phase;
    uint32_t now;
    bool weather_due;
    bool weather_active;
    bool allow_remark;
};
class WeatherChangeEvent {
public:
    void Reset() { changes_ = weather::Changes{}; }
    bool Tick(const AutomaticEventContext& context, bool available) {
        if (!context.weather_due) return false;
        const int64_t time_us = esp_timer_get_time();
        changes_.Observe(environment::ReadAppearance(), time_us, context.weather_active);
        if (!available || !changes_.Ready(time_us)) return false;
        const auto* config = voice::Current();
        if (!config || !voice::Request(*config, "weather_change", changes_.Text())) return false;
        changes_.Accepted(time_us);
        ESP_LOGI("STAGE1", "[WEATHER_CHANGE] phase=requested transport=monologue text=%s",
                 changes_.Text());
        return true;
    }
private:
    weather::Changes changes_;
};
class ConversationRemarkEvent {
public:
    void Reset() {} // Application owns and clears the server authorization.
    bool Tick(const AutomaticEventContext& context, bool available) {
        if (!context.allow_remark) return false;
        const auto* config = voice::Current();
        const auto session = Application::GetInstance().TakeDueConversationRemark(
            available, quiet_mode::Active());
        constexpr unsigned kChancePercent = 30;
        return !session.empty() && config && config->monologue_enabled &&
               esp_random() % 100 < kChancePercent &&
               voice::Request(*config, "conversation_remark", session.c_str());
    }
};
class MonologueEvent {
public:
    void Reset() {} // SpeechManager owns the persistent interval.
    bool Tick(const AutomaticEventContext& context, bool available) {
        const auto* config = voice::Current();
        return config && voice::TickMonologue(*config, context.phase, available, context.now);
    }
};
// Add/remove independent speech events in this registry. Existing event
// order is weather -> conversation remark -> monologue.
using AutomaticEventManager = EventManager<AutomaticEventContext, WeatherChangeEvent, ConversationRemarkEvent, MonologueEvent>;
} // namespace stackchan::stage1
