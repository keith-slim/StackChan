#include "../main/stackchan/port_stage1/speech_face_policy.h"
#include <cassert>
#include <cstring>
using namespace stackchan::stage1;
int main() {
    // Wake greeting: caption only when paired with scheduled audio.
    assert(GreetingFor(WakeReason::Word) == WakeGreeting::CaptionAudio);
    assert(GreetingFor(WakeReason::Timer) == WakeGreeting::CaptionAudio);
    assert(GreetingFor(WakeReason::Morning) == WakeGreeting::CaptionAudio);
    assert(GreetingFor(WakeReason::Touch) == WakeGreeting::AudioOnly);
    assert(GreetingFor(WakeReason::Manual) == WakeGreeting::None);
    assert(GreetingFor(WakeReason::None) == WakeGreeting::None);
    assert(GreetingFor(WakeReason::Timer, true) == WakeGreeting::None);
    assert(GreetingFor(WakeReason::Touch, true) == WakeGreeting::AudioOnly);
    assert(PhraseFor(WakeReason::Word) == GreetingPhrase::WakeWord);
    assert(PhraseFor(WakeReason::Manual) == GreetingPhrase::None);

    // Mouth: exactly one surface per context.
    MouthContext c;
    assert(DecideMouthSurface(c) == MouthSurface::None);
    c.pcm_fresh = true;
    assert(DecideMouthSurface(c) == MouthSurface::Avatar);
    c.pcm_fresh = false; c.pcm_was_fresh = true;  // closing write
    assert(DecideMouthSurface(c) == MouthSurface::Avatar);
    c.rest_overlay = true; c.pcm_fresh = true;    // nap/startled: overlay mouth
    assert(DecideMouthSurface(c) == MouthSurface::RestOverlay);
    assert(!AvatarMouthWritable(c));
    c.rest_overlay = false; c.thinking = true;    // thinking overlay mouth
    assert(DecideMouthSurface(c) == MouthSurface::ThinkingOverlay);
    c.thinking = false; c.modify_locked = true;   // IMU/low battery
    assert(DecideMouthSurface(c) == MouthSurface::None);

    // Standalone monologue while awake: no scene owns the face
    // (own_face=false, phase Awake), no conversation pose, no overlay;
    // fresh PCM designates the avatar mouth, and it must be visible.
    MouthContext monologue;
    monologue.pcm_fresh = true;
    assert(DecideMouthSurface(monologue) == MouthSurface::Avatar);
    assert(AvatarMouthWritable(monologue));
    assert(AvatarMouthVisible(DecideMouthSurface(monologue)));
    monologue.pcm_fresh = false; monologue.pcm_was_fresh = true;
    assert(DecideMouthSurface(monologue) == MouthSurface::Avatar); // closing write
    // Overlay surfaces keep the avatar mouth hidden (single writer).
    assert(!AvatarMouthVisible(MouthSurface::RestOverlay));
    assert(!AvatarMouthVisible(MouthSurface::ThinkingOverlay));
    assert(!AvatarMouthVisible(MouthSurface::None));

    // Lease failure must not silence audible speech on the avatar
    // surface; overlay/none surfaces never drive the avatar mouth.
    assert(AvatarMouthDrive(MouthSurface::Avatar, true));
    assert(!AvatarMouthDrive(MouthSurface::Avatar, false));
    assert(!AvatarMouthDrive(MouthSurface::RestOverlay, true));
    assert(!AvatarMouthDrive(MouthSurface::ThinkingOverlay, true));
    assert(!AvatarMouthDrive(MouthSurface::None, true));

    // Nap test sequence, fake clock: queued during NapSleep, manual
    // wake (no caption), pending fires only once Awake, then fresh PCM
    // designates the avatar mouth. Each step asserts the policy state
    // the firmware route must be in; no step may speak over the nap.
    {
        PendingAnnouncement pending;
        assert(pending.Queue("monologue", "test", 0));
        assert(GreetingFor(WakeReason::Manual) == WakeGreeting::None);
        MouthContext nap; nap.rest_overlay = true; nap.pcm_fresh = true;
        assert(DecideMouthSurface(nap) == MouthSurface::RestOverlay);
        assert(!AvatarMouthDrive(DecideMouthSurface(nap), true));
        MouthContext wake; wake.rest_overlay = true;  // startled overlay
        assert(DecideMouthSurface(wake) == MouthSurface::RestOverlay);
        assert(!pending.Expired(5000));               // wake settles <20s
        MouthContext awake; awake.pcm_fresh = true;   // test speech PCM
        assert(DecideMouthSurface(awake) == MouthSurface::Avatar);
        assert(AvatarMouthDrive(DecideMouthSurface(awake), true));
        assert(AvatarMouthVisible(DecideMouthSurface(awake)));
        pending.Clear();
        assert(!pending.Active());
    }

    // Pending announcement: single slot, deadline, kind preserved.
    PendingAnnouncement p;
    assert(!p.Active());
    assert(p.Queue("monologue", "hello", 1000));
    assert(p.Active() && std::strcmp(p.Kind(), "monologue") == 0);
    assert(!p.Queue("test", "second", 1001));     // busy: no overwrite
    assert(!p.Expired(1000 + PendingAnnouncement::kDeadlineMs));
    assert(p.Expired(1000 + PendingAnnouncement::kDeadlineMs + 1));
    p.Clear();
    assert(!p.Active() && p.Queue("test", "again", 5000));
    assert(std::strcmp(p.Kind(), "test") == 0);
    return 0;
}
