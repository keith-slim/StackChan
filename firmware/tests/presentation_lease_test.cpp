#include "stackchan/controllers/presentation_lease.h"
#include "stackchan/events/sleep/manual_sleep_event.h"
#include <cassert>
using namespace stackchan::stage1;
using namespace stackchan::events;

static constexpr ResourceMask kFace = Mask(Resource::Expression) | Mask(Resource::Mouth);

static void lease_set_semantics() {
    EventManager<4> manager;
    PresentationLease face{ServiceOwner::ExpressionPresentation, kFace};
    assert(manager.ResourcesAvailable(kFace) && !face.Held());

    // Idempotent per owner: repeated Acquire (SetEmotion per packet,
    // subtitle fallback, SPEAKING status + speaking modifier) is one
    // hold, cleared by a single Release. A per-call refcount stranded
    // the underlying lease here and blocked the nap scene.
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(face.HeldBy(FaceLeaseOwner::Emotion));
    assert(!manager.ResourcesAvailable(kFace));
    face.Release(FaceLeaseOwner::Emotion);
    assert(!face.Held() && manager.ResourcesAvailable(kFace));

    // Owners are independent: underlying lease held until the last one.
    assert(face.Acquire(manager, FaceLeaseOwner::Conversation));
    assert(face.Acquire(manager, FaceLeaseOwner::Speaking));
    assert(face.Acquire(manager, FaceLeaseOwner::Speaking));
    face.Release(FaceLeaseOwner::Speaking);
    assert(face.Held() && !manager.ResourcesAvailable(kFace));
    face.Release(FaceLeaseOwner::WakeSmile); // non-holder release is a no-op
    assert(face.Held() && !manager.ResourcesAvailable(kFace));
    face.Release(FaceLeaseOwner::Conversation);
    assert(!face.Held() && manager.ResourcesAvailable(kFace));

    // A failed acquire records no hold and cannot release another lease.
    PresentationLease other{ServiceOwner::SubtitlePresentation, kFace};
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(!other.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(!other.Held() && !other.HeldBy(FaceLeaseOwner::Emotion));
    other.Release(FaceLeaseOwner::Emotion);
    assert(face.Held() && !manager.ResourcesAvailable(kFace));
    face.ReleaseAll();
    assert(!face.Held() && manager.ResourcesAvailable(kFace));
    assert(other.Acquire(manager)); // default Display owner
    other.Release();
    assert(manager.ResourcesAvailable(kFace));
}

static void manual_sleep_after_conversation_drains() {
    // Regression: request_sleep admitted while conversation holds were
    // still draining; BeginManagedScene deferred NapDrowsy, then the
    // conversation ended but accumulated holds kept Expression|Mouth
    // busy, the deferred scene was dropped and the nap rescheduled.
    ManualSleepEvent::Manager manager;
    ManualSleepEvent manual(manager);
    Clock clock;
    assert(manual.Initialize());
    PresentationLease face{ServiceOwner::ExpressionPresentation, kFace};

    // Conversation turn: emotion packets, speaking status + modifier,
    // conversation pose. Each route acquires idempotently.
    assert(face.Acquire(manager, FaceLeaseOwner::Conversation));
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(face.Acquire(manager, FaceLeaseOwner::Emotion));
    assert(face.Acquire(manager, FaceLeaseOwner::Speaking));
    assert(face.Acquire(manager, FaceLeaseOwner::Speaking));

    // Manual sleep admitted (standby, audio drained) -> NapDrowsy, but
    // the scene resources are not free yet, so the scene defers.
    manual.Publish(1000);
    assert(!manual.Service(1000));
    assert(manual.TryStart(clock, 1000, 12 * 60, true, true));
    assert(clock.CurrentPhase() == Phase::NapDrowsy);
    assert(!manager.ResourcesAvailable(kFace)); // BeginManagedScene defers

    ManualScenePending pending;
    pending.Arm(1000);
    assert(pending.Protected(1000));
    assert(pending.Protected(1000 + ManualScenePending::kDeadlineMs - 1));
    assert(!pending.Protected(1000 + ManualScenePending::kDeadlineMs));
    assert(pending.Expired(1000 + ManualScenePending::kDeadlineMs));

    // Conversation ends: each route releases exactly once
    // (EndConversation, FinishSpeakingAnimation, idle reconcile).
    face.Release(FaceLeaseOwner::Conversation);
    face.Release(FaceLeaseOwner::Emotion);
    face.Release(FaceLeaseOwner::Speaking);

    // The deferred NapDrowsy scene can now start within its deadline.
    assert(pending.Protected(2000));
    assert(manager.ResourcesAvailable(kFace));
    assert(clock.CurrentPhase() == Phase::NapDrowsy);
    const auto state = clock.Step({2000, 12 * 60, true, true, false, 0});
    assert(state.phase == Phase::NapDrowsy);
}

int main() {
    lease_set_semantics();
    manual_sleep_after_conversation_drains();
    return 0;
}
