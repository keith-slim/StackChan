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
