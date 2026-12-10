#pragma once
#include "action_event.h"
#include "../../controllers/motion/motion_completion.h"

namespace stackchan::stage1 {
using ControllerEventManager = events::EventManager<events::kEventCapacity>;
// The QR overlay is independent of the underlying avatar and conversation.
// It does not reserve the subtitle or face: both keep updating underneath.
class SetupQrEvent final : public events::ActionEvent {
public:
    SetupQrEvent() : ActionEvent({events::Id(events::EventType::SetupQr), 1, 0, 1, 0}) {}
};
class IdleExpressionEvent final : public events::ActionEvent {
public:
    IdleExpressionEvent() : ActionEvent({events::Id(events::EventType::IdleExpression), 1,
        events::Mask(events::Resource::Expression) | events::Mask(events::Resource::Mouth), 1, 0}) {}
};
class IdleMotionEvent final : public events::ActionEvent {
public:
    IdleMotionEvent() : ActionEvent({events::Id(events::EventType::IdleMotion), 1,
        events::Mask(events::Resource::ServoYaw) | events::Mask(events::Resource::ServoPitch), 1, 0}) {}
    // The event owns only its exact command receipt. No reference to a
    // modifier or temporary callback is retained after synchronous admission.
    template<class Motion, class Start>
    bool Run(ControllerEventManager& manager, uint32_t now, Motion& motion, Start start) {
        if (manager.Status(Describe().type) != events::State::Idle) return false;
        motion_ = &motion;
        poll_ = [](void* object, MotionCompletion& completion, uint32_t tick) {
            return completion.Poll(*static_cast<Motion*>(object), tick);
        };
        return Offer(manager, now, [&](const events::Context& context) {
            start(context.token);
            completion_.Capture(motion, now);
            return events::Result::Running;
        }, nullptr, this,
        [](void* owner, const events::Context& context, events::Result) {
            // On interruption, existing motion owners retain their normal
            // command-replacement behavior. Do not stop an unrelated target.
            return static_cast<IdleMotionEvent*>(owner)->Finished(context.now);
        }, {}, events::Dependency::AfterSuccess,
        [](void* owner, const events::Context& context) {
            auto* self = static_cast<IdleMotionEvent*>(owner);
            if (!self->Finished(context.now)) return events::Result::Running;
            return self->completion_.Failed() ? events::Result::Failed : events::Result::Completed;
        });
    }
private:
    bool Finished(uint32_t now) { return !motion_ || poll_(motion_, completion_, now); }
    MotionCompletion completion_;
    void* motion_ = nullptr;
    bool (*poll_)(void*, MotionCompletion&, uint32_t) = nullptr;
};
class GestureEvent final : public events::ActionEvent {
public:
    static constexpr auto kNeck = events::Mask(events::Resource::ServoYaw) | events::Mask(events::Resource::ServoPitch);
    static constexpr auto kFace = events::Mask(events::Resource::Expression) |
        events::Mask(events::Resource::Mouth) | events::Mask(events::Resource::Lighting);
    GestureEvent() : ActionEvent({events::Id(events::EventType::Gesture), 60, kNeck, 1, 0}) {}
    template<class Motion>
    void Capture(Motion& motion, uint32_t now) { completion_.Capture(motion, now); }
    template<class Motion>
    bool Settled(Motion& motion, uint32_t now) { return completion_.Poll(motion, now); }
private:
    MotionCompletion completion_;
};
class TouchReactionEvent final : public events::ActionEvent {
public:
    TouchReactionEvent() : ActionEvent({events::Id(events::EventType::TouchReaction), 50,
        events::Mask(events::Resource::Expression) | events::Mask(events::Resource::Mouth), 1, 0}) {}
};
class ImuShakeEvent final : public events::ActionEvent {
public:
    ImuShakeEvent() : ActionEvent({events::Id(events::EventType::ImuShake), 50,
        events::Mask(events::Resource::Expression) | events::Mask(events::Resource::Mouth), 1, 0}) {}
};
class RgbTestEvent final : public events::ActionEvent {
public:
    static constexpr auto kLighting = events::Mask(events::Resource::Lighting);
    RgbTestEvent() : ActionEvent({events::Id(events::EventType::RgbTest), 20, 0, 1, 0}) {}
};
class PersonSearchEvent final : public events::ActionEvent {
public:
    static constexpr auto kYaw = events::Mask(events::Resource::ServoYaw);
    PersonSearchEvent() : ActionEvent({events::Id(events::EventType::PersonSearch), 70, 0, 1, 0}) {}
};
class FaceTrackingEvent final : public events::ActionEvent {
public:
    FaceTrackingEvent() : ActionEvent({events::Id(events::EventType::FaceTracking), 65, 0, 1, 0}) {}
};
// One event per existing Clock scene, not one per animation frame or phase.
class SceneEvent : public events::ActionEvent {
public:
    static constexpr auto kFace = events::Mask(events::Resource::Expression) |
        events::Mask(events::Resource::Mouth);
    static constexpr auto kNeck = GestureEvent::kNeck;
    static constexpr auto kLight = events::Mask(events::Resource::Lighting);
    static constexpr auto kBacklight = events::Mask(events::Resource::Backlight);
    SceneEvent(events::EventType type, uint8_t priority)
        : ActionEvent({events::Id(type), priority, kFace, 1, 0}) {}
};
class NapEvent final : public SceneEvent {
public: NapEvent() : SceneEvent(events::EventType::Nap, 50) {}
};
class NightSleepEvent final : public SceneEvent {
public: NightSleepEvent() : SceneEvent(events::EventType::NightSleep, 60) {}
};
class WakeUpEvent final : public SceneEvent {
public: WakeUpEvent() : SceneEvent(events::EventType::WakeUp, 80) {}
};
class TheatreEvent final : public SceneEvent {
public: TheatreEvent() : SceneEvent(events::EventType::Theatre, 40) {}
};
class LowBatteryEvent final : public events::ActionEvent {
public:
    LowBatteryEvent() : ActionEvent({events::Id(events::EventType::LowBattery),100,0,1,0}) {}
};
class ControllerEvents {
public:
    bool Initialize(ControllerEventManager& manager) {
        if (!registered_) registered_ = manager.Register(setup_qr) && manager.Register(idle_expression) && manager.Register(idle_motion) && manager.Register(gesture) && manager.Register(touch_reaction) && manager.Register(imu_shake) && manager.Register(rgb_test) && manager.Register(person_search) && manager.Register(face_tracking) &&
            manager.Register(nap) && manager.Register(night_sleep) && manager.Register(wake_up) && manager.Register(theatre) && manager.Register(low_battery);
        return registered_;
    }
    SetupQrEvent setup_qr;
    IdleExpressionEvent idle_expression;
    IdleMotionEvent idle_motion;
    GestureEvent gesture;
    TouchReactionEvent touch_reaction;
    ImuShakeEvent imu_shake;
    RgbTestEvent rgb_test;
    PersonSearchEvent person_search;
    FaceTrackingEvent face_tracking;
    NapEvent nap;
    NightSleepEvent night_sleep;
    WakeUpEvent wake_up;
    TheatreEvent theatre;
    LowBatteryEvent low_battery;
private:
    bool registered_ = false;
};
// Same LVGL serialization as Stage1 and the display callbacks. These accessors
// do not grant permission to call the manager from audio/network workers.
ControllerEventManager& ManagedEvents();
ControllerEvents& ManagedControllers();
bool ScenePresentationOwns(events::ResourceMask mask);
} // namespace stackchan::stage1
