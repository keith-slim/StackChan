#pragma once
// Single policy table for speech/face arbitration.
//
// Root model (one authority per concern, no per-route exceptions):
//  - Wake greeting: WakeReason -> greeting kind, decided here only.
//    A caption is shown only when matching audio is scheduled by the
//    same route; silent wakes never show a bubble.
//  - Mouth: actual speaker PCM is the signal; exactly one surface
//    writes the mouth per tick (avatar, rest overlay, thinking
//    overlay, or none). Visibility is owned by scene enter/exit,
//    never by the PCM follower.
//  - Face lease: owner-tagged hold set (see PresentationLease);
//    Acquire is idempotent per owner, a release only drops the
//    caller's own hold.
//  - Pending announcement: one bounded slot with a deadline, used
//    by manual voice tests queued behind a wake.
#include <cstdint>
#include <cstring>
#include "stage1_clock.h"

namespace stackchan::stage1 {

// ---- Wake greeting policy -------------------------------------------------
enum class WakeGreeting : uint8_t {
    None,          // silent wake (manual test): queued speech follows
    CaptionAudio,  // local caption + scheduled greeting audio
    AudioOnly,     // audio-paced subtitles only, no local caption
};
inline WakeGreeting GreetingFor(WakeReason reason, bool quiet = false) {
    // Timer greeting is autonomous: quiet suppresses audio, so the
    // caption must not appear alone either.
    if (quiet && reason == WakeReason::Timer) return WakeGreeting::None;
    switch (reason) {
        case WakeReason::Word:    return WakeGreeting::CaptionAudio;
        case WakeReason::Timer:   return WakeGreeting::CaptionAudio;
        case WakeReason::Morning: return WakeGreeting::CaptionAudio;
        case WakeReason::Touch:   return WakeGreeting::AudioOnly;
        case WakeReason::Manual:  return WakeGreeting::None;
        case WakeReason::None:    return WakeGreeting::None;
    }
    return WakeGreeting::None;
}
// Which configured phrase a caption/audio greeting uses.
enum class GreetingPhrase : uint8_t { None, WakeWord, Timer, Morning };
inline GreetingPhrase PhraseFor(WakeReason reason) {
    switch (reason) {
        case WakeReason::Word:    return GreetingPhrase::WakeWord;
        case WakeReason::Timer:   return GreetingPhrase::Timer;
        case WakeReason::Morning: return GreetingPhrase::Morning;
        default:                  return GreetingPhrase::None;
    }
}

// ---- Mouth surface --------------------------------------------------------
enum class MouthSurface : uint8_t { None, Avatar, RestOverlay, ThinkingOverlay };
struct MouthContext {
    bool rest_overlay = false;     // sleep/yawn/startled scene owns the face
    bool thinking = false;         // conversation thinking pose
    bool modify_locked = false;    // IMU shake / low battery owns the face
    bool pcm_fresh = false;
    bool pcm_was_fresh = false;    // one closing write on the stale edge
};
// The single mouth writer for this tick. PCM freshness only decides
// whether the avatar mouth is driven; overlays draw their own mouth
// from the same PCM level inside scene Draw().
inline MouthSurface DecideMouthSurface(const MouthContext& c) {
    if (c.modify_locked) return MouthSurface::None;
    if (c.rest_overlay) return MouthSurface::RestOverlay;
    if (c.thinking) return MouthSurface::ThinkingOverlay;
    if (c.pcm_fresh || c.pcm_was_fresh) return MouthSurface::Avatar;
    return MouthSurface::None;
}
inline bool AvatarMouthWritable(const MouthContext& c) {
    return DecideMouthSurface(c) == MouthSurface::Avatar;
}
// The designated writer's mouth must be visible. Scene/pose enter-exit
// hides the avatar mouth (startled, thinking overlay); if that restore
// is missed, PCM lip sync animates an invisible mouth (standalone
// monologue after a conversation). Visibility therefore follows the
// surface selection, not only scene enter/exit.
inline bool AvatarMouthVisible(MouthSurface surface) {
    return surface == MouthSurface::Avatar;
}
// Actual PCM on the designated avatar surface always drives the mouth.
// The face lease is arbitration against other owners (idle expression,
// gestures); it is not a gate on speech that is already audible. Gating
// on it made lip sync silently stop whenever another owner held
// Expression|Mouth at PCM start, with no log and no retry.
inline bool AvatarMouthDrive(MouthSurface surface, bool pcm_fresh) {
    return surface == MouthSurface::Avatar && pcm_fresh;
}

// ---- Face lease owners ----------------------------------------------------
enum class FaceLeaseOwner : uint8_t {
    Display = 0, Conversation, WakeSmile, Emotion, Speaking, IdleRecovery,
    Count
};

// ---- Pending announcement -------------------------------------------------
// One bounded slot: speech queued behind a wake/scene transition.
// Expires instead of waiting forever; a second request is rejected.
class PendingAnnouncement {
public:
    static constexpr uint32_t kDeadlineMs = 20000;
    static constexpr size_t kTextCapacity = 513;
    bool Queue(const char* kind, const char* text, uint32_t now) {
        if (active_ || !kind || !text) return false;
        const size_t len = std::strlen(text);
        if (len < 1 || len >= kTextCapacity) return false;
        std::memcpy(text_, text, len + 1);
        monologue_ = std::strcmp(kind, "monologue") == 0;
        since_ = now;
        active_ = true;
        return true;
    }
    bool Active() const { return active_; }
    bool Expired(uint32_t now) const {
        return active_ && static_cast<uint32_t>(now - since_) > kDeadlineMs;
    }
    const char* Kind() const { return monologue_ ? "monologue" : "test"; }
    const char* Text() const { return text_; }
    void Clear() { active_ = false; text_[0] = '\0'; }
private:
    bool active_ = false;
    bool monologue_ = false;
    uint32_t since_ = 0;
    char text_[kTextCapacity] = {};
};

// ---- Deferred manual sleep scene ------------------------------------------
// A manual sleep request is admitted (clock enters NapDrowsy) before the
// scene resources are known free: conversation face/lighting holds may
// still be draining. The deferred scene is protected until this deadline
// so trailing conversation callbacks, interrupts and scene resets cannot
// silently drop the explicit request; it retries each tick and expires
// instead of sleeping much later than asked.
class ManualScenePending {
public:
    static constexpr uint32_t kDeadlineMs = 60001; // ManualSleepEvent::kWaitMs
    void Arm(uint32_t now) { deadline_ = now + kDeadlineMs; active_ = true; }
    bool Active() const { return active_; }
    bool Protected(uint32_t now) const {
        return active_ && static_cast<int32_t>(deadline_ - now) > 0;
    }
    bool Expired(uint32_t now) const { return active_ && !Protected(now); }
    void Clear() { active_ = false; }
private:
    bool active_ = false;
    uint32_t deadline_ = 0;
};

} // namespace stackchan::stage1
