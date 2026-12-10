#include "stackchan/events/core/controller_events.h"
#include <cassert>
using namespace stackchan::events;
using namespace stackchan::stage1;
struct FakeServo {
    uint32_t revision = 0;
    bool moving = false;
    bool available = true;
    bool isMotionAvailable() const { return available; }
    unsigned reads = 0;
    uint32_t getCommandRevision() const { return revision; }
    bool isMoving() { ++reads; return moving; }
};
struct FakeMotion {
    FakeServo yaw, pitch;
    FakeServo& yawServo() { return yaw; }
    FakeServo& pitchServo() { return pitch; }
};
static void motion_cases() {
    ControllerEventManager manager;
    ControllerEvents events;
    assert(events.Initialize(manager));
    FakeMotion motion;
    int commands=0;
    auto start=[&](Token event) { assert(event && event.type == Id(EventType::IdleMotion)); ++commands; ++motion.yaw.revision; ++motion.pitch.revision; motion.yaw.moving=motion.pitch.moving=true; };
    constexpr auto yaw=Mask(Resource::ServoYaw), pitch=Mask(Resource::ServoPitch);
    assert(events.idle_motion.Run(manager,100,motion,start));
    assert(!manager.ResourcesAvailable(yaw|pitch));
    assert(!events.idle_motion.Run(manager,101,motion,start) && commands==1);
    manager.Service(110);
    assert(motion.yaw.reads==1 && motion.pitch.reads==1);
    manager.Service(120);
    assert(motion.yaw.reads==1);
    // Another (legacy or manual) command replaces yaw. Never poll or
    // cancel that new command as if it belonged to this old event.
    ++motion.yaw.revision;
    manager.Service(130);
    assert(!manager.ResourcesAvailable(yaw|pitch));
    motion.pitch.moving=false;
    manager.Service(310);
    assert(manager.ResourcesAvailable(yaw|pitch));
    assert(motion.yaw.moving && motion.yaw.reads==1);
    assert(events.idle_motion.Run(manager,400,motion,start));
    manager.CancelAll(401);
    assert(manager.Status(Id(EventType::IdleMotion))==State::Stopping);
    assert(!manager.ResourcesAvailable(yaw|pitch));
    motion.yaw.moving=motion.pitch.moving=false;
    manager.Service(601);
    assert(manager.ResourcesAvailable(yaw|pitch));
    // Quarantine retires the event's receipt without claiming physical stop.
    assert(events.idle_motion.Run(manager,700,motion,start));
    motion.yaw.available=false;
    motion.pitch.moving=false;
    manager.Service(701);
    assert(manager.ResourcesAvailable(yaw|pitch));
    assert(motion.yaw.moving); // still physically unknown; hardware gate owns recovery
}
int main() {
    motion_cases();
    {
        ControllerEventManager manager;
        ControllerEvents events;
        assert(events.Initialize(manager));
        Token neck, shake;
        auto start = [](const Context&) { return Result::Running; };
        assert(events.gesture.Offer(manager, 1, start, &neck));
        assert(events.imu_shake.Offer(manager, 2, start, &shake));
        assert(!manager.AcquireOptional(shake, GestureEvent::kNeck));
        assert(!events.touch_reaction.Offer(manager, 3, start));
        assert(manager.IsRunning(neck));
        assert(manager.Complete(neck, 4));
        assert(manager.AcquireOptional(shake, GestureEvent::kNeck));
        assert(!manager.ResourcesAvailable(GestureEvent::kNeck));
        assert(manager.Cancel(shake, 5));
        assert(manager.ResourcesAvailable(GestureEvent::kNeck | SceneEvent::kFace));
    }
    {
        ControllerEventManager manager;
        ControllerEvents events;
        assert(events.Initialize(manager));
        Token gesture;
        bool stopped = false;
        assert(events.gesture.Offer(manager, 1, [](const Context&) { return Result::Running; },
            &gesture, &stopped, [](void* owner, const Context&, Result) { return *static_cast<bool*>(owner); },
            {}, Dependency::AfterSuccess, nullptr, GestureEvent::kFace));
        assert(!manager.ReleaseStoppedResources(gesture, GestureEvent::kFace));
        assert(manager.Complete(gesture, 2));
        assert(manager.ReleaseStoppedResources(gesture, GestureEvent::kFace));
        ResourceLease face;
        assert(manager.AcquireService(face, ServiceOwner::ExpressionPresentation, GestureEvent::kFace));
        assert(!manager.ResourcesAvailable(GestureEvent::kNeck));
        assert(manager.ReleaseStoppedResources(gesture, GestureEvent::kFace));
        assert(!manager.ResourcesAvailable(GestureEvent::kFace));
        stopped = true;
        manager.Service(3);
        assert(manager.ResourcesAvailable(GestureEvent::kNeck));
        assert(!manager.ReleaseStoppedResources(gesture, GestureEvent::kFace));
        assert(!manager.ResourcesAvailable(GestureEvent::kFace));
        face.Reset();
    }

    {
        ControllerEventManager manager;
        ControllerEvents events;
        assert(events.Initialize(manager));
        Token rgb;
        assert(events.rgb_test.Offer(manager,1,[](const Context&) { return Result::Running; },&rgb));
        assert(manager.AcquireOptional(rgb,RgbTestEvent::kLighting));
        assert(!manager.ResourcesAvailable(RgbTestEvent::kLighting));
        // Suspend test without deleting the requested event; resume after
        // another lighting owner has released the same resource.
        assert(manager.ReleaseOptional(rgb,RgbTestEvent::kLighting));
        Token gesture;
        assert(events.gesture.Offer(manager,2,[](const Context&) { return Result::Running; }, &gesture, nullptr, nullptr, {}, Dependency::AfterSuccess, nullptr, GestureEvent::kFace));
        assert(!manager.AcquireOptional(rgb,RgbTestEvent::kLighting));
        assert(manager.Complete(gesture,3));
        assert(manager.AcquireOptional(rgb,RgbTestEvent::kLighting));
        assert(manager.Complete(rgb,4));
        assert(manager.ResourcesAvailable(RgbTestEvent::kLighting));
    }
    {
        ControllerEventManager manager;
        ControllerEvents events;
        assert(events.Initialize(manager));
        Token gesture;
        auto start = [](const Context&) { return Result::Running; };
        assert(events.gesture.Offer(manager, 1, start, &gesture, nullptr, nullptr, {}, Dependency::AfterSuccess, nullptr, GestureEvent::kFace));
        assert(manager.Resources().Held(gesture) == (GestureEvent::kNeck | GestureEvent::kFace));
        assert(!manager.ReleaseOptional(gesture, GestureEvent::kFace));
        assert(!events.idle_expression.Offer(manager, 2, [](const Context&) { return Result::Completed; }));
        assert(manager.Complete(gesture, 3));
        assert(events.gesture.Offer(manager, 4, start, &gesture));
        assert(manager.Resources().Held(gesture) == GestureEvent::kNeck);
        assert(events.idle_expression.Offer(manager, 5, [](const Context&) { return Result::Completed; }));
        assert(manager.Cancel(gesture, 6));
    }
    ControllerEventManager manager;
    ControllerEvents events;
    assert(events.Initialize(manager) && events.Initialize(manager));
    int writes = 0;
    auto draw = [&](const Context&) { ++writes; return Result::Completed; };
    assert(events.idle_expression.Offer(manager, 1, draw));
    assert(writes == 1 && manager.ResourcesAvailable(Mask(Resource::Expression)));
    int overlays = 0;
    Token qr;
    auto show = [&](const Context&) { ++overlays; return Result::Running; };
    auto hide = [](void* owner, const Context&, Result) { --*static_cast<int*>(owner); return true; };
    assert(events.setup_qr.Offer(manager, 2, show, &qr, &overlays, hide));
    assert(qr && overlays == 1 && manager.Status(Id(EventType::SetupQr)) == State::Running);
    assert(events.idle_expression.Offer(manager, 3, draw)); // overlay does not block underlying avatar
    assert(!events.setup_qr.Offer(manager, 4, show));
    assert(manager.Complete(qr, 5) && overlays == 0);
    auto old = qr;
    assert(events.setup_qr.Offer(manager, 6, show, &qr, &overlays, hide));
    assert(!manager.Complete(old, 7) && overlays == 1);
    manager.CancelAll(8);
    assert(overlays == 0 && manager.LastResult(qr) == Result::Canceled);
    assert(!events.setup_qr.Offer(manager, 9, [](const Context&) { return Result::Failed; }));
    assert(manager.Status(Id(EventType::SetupQr)) == State::Idle);
}
