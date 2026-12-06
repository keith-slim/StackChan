#include "lighting_controller.h"
#include "../../events/core/controller_events.h"
#include "../../addons/neon_light/rgb_test.h"
#include "../../port_stage1/port_stage1.h"
#include "../presentation_lease.h"
#include <cstring>
#include <hal/hal.h>

namespace stackchan::stage1 {
namespace {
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
    void SetConversation(uint8_t red, uint8_t green, uint8_t blue) {
        if (BeginConversation()) GetHAL().setConversationRgbColor(red, green, blue);
    }
    void SetConversationRandom() {
        if (BeginConversation()) GetHAL().setConversationRandomRgb();
    }
    void ReleaseConversation() {
        GetHAL().releaseConversationRgbColor();
        conversation_.Release();
    }
private:
    bool BeginConversation() {
        // Suspend (not cancel) the Web random request before taking the
        // actual layer. The sleep blackout remains the existing top layer.
        Tick(false, false);
        return ScenePresentationOwns(RgbTestEvent::kLighting) || conversation_.Acquire(ManagedEvents());
    }
    PresentationLease conversation_{events::ServiceOwner::LightingPresentation, RgbTestEvent::kLighting};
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
