#pragma once
#include "../events/sleep/manual_sleep_event.h"
#include "../port_stage1/automatic_events.h"
#include "../events/core/controller_events.h"

namespace stackchan::stage1 {
void RecordEventLifecycle(const events::LifecycleRecord& record);
// These event classes run on Application's existing owner task. The external
// registry holds their exact generation and resources, never the audio state.
struct ConversationEvent {
    static constexpr events::Descriptor Describe() { return {events::Id(events::EventType::Conversation),100,0,0,0}; }
};
struct WakeReplyEvent {
    static constexpr events::Descriptor Describe() { return {events::Id(events::EventType::WakeReply),100,events::Mask(events::Resource::AudioOutput),0,0}; }
};
struct NotificationEvent {
    static constexpr events::Descriptor Describe() { return {events::Id(events::EventType::Notification),90,events::Mask(events::Resource::AudioOutput),0,0}; }
};
struct WakeReplyPreparationEvent {
    static constexpr events::Descriptor Describe() { return {events::Id(events::EventType::WakeReplyPreparation),20,events::Mask(events::Resource::LiveSession),0,0}; }
};
// The Stage1 owner task is the only caller of lifecycle operations.
// Other tasks retain their existing atomic/mailbox request boundaries.
class StackChanRuntime {
public:
    StackChanRuntime() : manager(nullptr, RecordEventLifecycle), manual_sleep(manager), automatic_events(manager) {}
    bool Initialize() {
        if (!external_registered_) {
            external_registered_ = manager.RegisterExternal(ConversationEvent::Describe(), true) &&
                manager.RegisterExternal(WakeReplyEvent::Describe(), true) &&
                manager.RegisterExternal(NotificationEvent::Describe()) &&
                manager.RegisterExternal(WakeReplyPreparationEvent::Describe()) &&
                manager.RegisterExternal({events::Id(events::EventType::Greeting), 80, SpeechEventBase::kResources, 0, 0}, true) &&
                manager.RegisterExternal({events::Id(events::EventType::LowBattery), 100, SpeechEventBase::kResources, 0, 0});
        }
        return external_registered_ && manual_sleep.Initialize() && automatic_events.Initialize() && voice::BindLifecycle(manager) && controllers.Initialize(manager);
    }
    void Reset(uint32_t now) {
        manager.CancelAll(now);
        manual_sleep.Reset(now);
        automatic_events.Reset();
        manager.Service(now);
    }
    LifecycleManager manager;
    ManualSleepEvent manual_sleep;
    AutomaticEvents automatic_events;
    ControllerEvents controllers;
private:
    bool external_registered_ = false;
};
} // namespace stackchan::stage1
