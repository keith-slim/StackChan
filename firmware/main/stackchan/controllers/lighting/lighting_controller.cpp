#include "lighting_controller.h"
#include "conversation_lighting_request.h"
#include "../../events/core/controller_events.h"
#include "../../addons/neon_light/rgb_test.h"
#include "../../port_stage1/port_stage1.h"
#include "../presentation_lease.h"
#include <cstring>
#include <esp_log.h>
#include <hal/hal.h>

namespace stackchan::stage1 {
namespace {
constexpr const char* TAG = "LIGHTING";
class LightingController {
public:
    bool Request(const char* name) {
        if (!name || !CanRunRgbTest()) return false;
        auto& hal = GetHAL();
        auto& manager = ManagedEvents();
        auto& event = ManagedControllers().rgb_test;
        const auto now = hal.millis();
        if (token_ && !hal.isRandomRgbTestRequested()) manager.Complete(token_, now, events::Result::Canceled);
        const bool random = std::strcmp(name, "Random") == 0;
        const auto* color = rgb_test::Find(name);
        if (!random && !color) return false;
        if (random && token_) return true; // same already-requested test
        if (token_) manager.Complete(token_, now, events::Result::Canceled);
        if (!random) {
            return event.Offer(manager, now, [&](const events::Context&) {
                rgb_test::Apply(*color);
                return events::Result::Completed;
            }, nullptr, nullptr, nullptr, {}, events::Dependency::AfterSuccess, nullptr, RgbTestEvent::kLighting);
        }
        // The request survives pauses. The actual random layer owns lighting
        // only while running; retain the pre-existing conversation/sleep layer.
        if (!event.Offer(manager, now, [](const events::Context&) { return events::Result::Running; },
            &token_, this, [](void* owner, const events::Context&, events::Result) {
                auto* self = static_cast<LightingController*>(owner);
                GetHAL().stopRandomRgbTest();
                self->token_ = {};
                return true;
            })) return false;
        if (!manager.AcquireOptional(token_, RgbTestEvent::kLighting) || !hal.startRandomRgbTest()) {
            manager.Complete(token_, now, events::Result::Failed);
            return false;
        }
        return true;
    }
    void Tick(bool allowed, bool shutdown) {
        if (shutdown && pending_.Cancel()) ESP_LOGI(TAG, "[LED] phase=cancel reason=shutdown");
        const bool waiting = pending_.Pending();
        // Suspend the test before attempting the conversation lease. While
        // waiting, do not allow a random Web test to reclaim that resource.
        TickTestLayer(allowed && !waiting, shutdown);
        if (waiting && !shutdown) TryPending(GetHAL().millis());
    }
    void SetConversation(uint8_t red, uint8_t green, uint8_t blue) {
        Submit({red, green, blue, false});
    }
    void SetConversationRandom() {
        Submit({0, 0, 0, true});
    }
    void ReleaseConversation() {
        const bool canceled = pending_.Cancel();
        GetHAL().releaseConversationRgbColor();
        conversation_.Release();
        if (canceled || applied_)
            ESP_LOGI(TAG, "[LED] phase=release pending=%d applied=%d", int(canceled), int(applied_));
        applied_ = false;
    }
private:
    void TickTestLayer(bool allowed, bool shutdown) {
        auto& hal = GetHAL();
        auto& manager = ManagedEvents();
        if (token_ && (shutdown || !hal.isRandomRgbTestRequested()))
            manager.Complete(token_, hal.millis(), events::Result::Canceled);
        if (token_) {
            allowed = allowed && !shutdown && manager.AcquireOptional(token_, RgbTestEvent::kLighting);
            // First suspend the actual LED layer, then release its ownership.
            hal.updateRandomRgb(allowed, shutdown);
            if (!allowed) manager.ReleaseOptional(token_, RgbTestEvent::kLighting);
        } else {
            // Conversation random and other HAL lighting remain operational.
            hal.updateRandomRgb(allowed, shutdown);
        }
    }
    void Submit(ConversationLightingRequest::Color color) {
        const auto now = GetHAL().millis();
        pending_.Submit(color, now);
        // Suspend (not cancel) the Web random request before taking the
        // actual layer. The sleep blackout remains the existing top layer.
        TickTestLayer(false, false);
        TryPending(now);
    }
    void TryPending(uint32_t now) {
        const auto result = pending_.Try(now, [&](const auto& color) {
            if (!ScenePresentationOwns(RgbTestEvent::kLighting) && !conversation_.Acquire(ManagedEvents()))
                return false;
            if (color.random) GetHAL().setConversationRandomRgb();
            else GetHAL().setConversationRgbColor(color.red, color.green, color.blue);
            applied_ = true;
            return true;
        });
        using Result = ConversationLightingRequest::Result;
        if (result == Result::None) return;
        const auto color = pending_.Requested();
        const auto age = static_cast<unsigned long>(pending_.Age(now));
        const char* mode = color.random ? "random" : "solid";
        const char* phase = result == Result::Recovered ? "recovered" : "applied";
        const unsigned red = color.red, green = color.green, blue = color.blue;
        if (result == Result::Deferred) {
            ESP_LOGW(TAG, "[LED] phase=deferred reason=lease_busy mode=%s rgb=%u,%u,%u", mode, red, green, blue);
        } else {
            ESP_LOGI(TAG, "[LED] phase=%s mode=%s rgb=%u,%u,%u elapsed_ms=%lu", phase, mode, red, green, blue, age);
        }
    }
    PresentationLease conversation_{events::ServiceOwner::LightingPresentation, RgbTestEvent::kLighting};
    ConversationLightingRequest pending_;
    bool applied_ = false;
    events::Token token_;
};
LightingController lighting;
}
bool RequestRgbTest(const char* name) { return lighting.Request(name); }
void TickRgbTest(bool allowed, bool shutdown) { lighting.Tick(allowed, shutdown); }
void SetConversationLighting(uint8_t red, uint8_t green, uint8_t blue) { lighting.SetConversation(red, green, blue); }
void SetConversationRandomLighting() { lighting.SetConversationRandom(); }
void ReleaseConversationLighting() { lighting.ReleaseConversation(); }
} // namespace stackchan::stage1
