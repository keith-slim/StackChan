#pragma once
// StackChan stage 1: deterministic, hardware-independent daily / nap / theatre state.
// All times are monotonic milliseconds; local time is used only for day/night boundaries.
#include <cstdint>
#include "../events/core/event_scheduler.h"
#include "nap_schedule.h"

namespace stackchan::stage1 {

enum class Phase : uint8_t {
    Boot, Awake, Theatre, NapDrowsy, NapYawn, NapSleep, NapWake,
    NightPending, NightDrowsy, NightMessage, NightYawn, NightSleep, NightTemporary, MorningWake, NightWake
};
enum class Kind : uint8_t { None, Sneeze, Hiccup, Hungry, Stretch, Idea, Shy, Yawn };
// Sleep wake sources match S3 DayNap: touch/pad, wake-word, timer.
enum class WakeReason : uint8_t { None, Touch, Word, Timer, Morning, Manual };
enum class NapDraw : uint8_t { None, Missed, Won };
struct Config {
    uint16_t wake_minute = 6 * 60;
    uint16_t sleep_minute = 23 * 60;
    bool theatre = true;
    bool naps = true;
    uint8_t nap_chance = 30;
    uint16_t theatre_min_seconds = 60;
    uint16_t theatre_max_seconds = 180;
    uint16_t nap_idle_min_minutes = 10;
    uint16_t nap_idle_max_minutes = 20;
    uint16_t nap_sleep_min_minutes = 5;
    uint16_t nap_sleep_max_minutes = 15;
};
inline bool ValidConfig(const Config& c) {
    return c.wake_minute < 1440 && c.sleep_minute < 1440 &&
           c.wake_minute != c.sleep_minute && c.nap_chance <= 100 &&
           c.nap_chance % 5 == 0 &&
           c.theatre_min_seconds >= 10 && c.theatre_max_seconds <= 3600 &&
           c.theatre_min_seconds <= c.theatre_max_seconds &&
           c.theatre_min_seconds % 10 == 0 && c.theatre_max_seconds % 10 == 0 &&
           c.nap_idle_min_minutes >= 1 && c.nap_idle_max_minutes <= 1440 &&
           c.nap_idle_min_minutes <= c.nap_idle_max_minutes &&
           c.nap_sleep_min_minutes >= 1 && c.nap_sleep_max_minutes <= 1440 &&
           c.nap_sleep_min_minutes <= c.nap_sleep_max_minutes;
}

struct Inputs {
    uint32_t ms;
    uint16_t minute;
    bool clock_valid;
    bool standby;
    bool activity;
    uint32_t random;
    bool voice_busy = false; // Voice generation/queue not yet fully drained.
    bool linked_event_pending = false; // Only blocks independent random events.
    bool sleep_home_ready = true; // Runtime's final timed neck movement has settled.
    bool nap_blocked = false; // Extra nap-only admission (actual device/wake/motion state).
};
struct State {
    Phase phase = Phase::Boot;
    Kind kind = Kind::None;
    // 0..8 are the nine source dream motifs; -1 means not currently visible.
    int8_t dream = -1;
    uint32_t phase_elapsed_ms = 0;
    bool day = true;
    WakeReason wake_reason = WakeReason::None;
    NapDraw nap_draw = NapDraw::None;
};

// Shared sleep preparation; preserve the automatic nap and night timings.
inline constexpr uint32_t kNightDrowsyMs = 10000;
inline constexpr uint32_t kNapDrowsyMs = 26500;
inline constexpr uint32_t kNightMessageMinMs = 3000;
inline constexpr uint32_t kSleepYawnMs = 3500;
inline constexpr uint32_t kSleepSettleMaxMs = 2000;

class Clock {
public:
    bool SetConfig(const Config& cfg) {
        if (!ValidConfig(cfg)) return false;
        if (cfg_.naps != cfg.naps || cfg_.nap_chance != cfg.nap_chance ||
            cfg_.nap_idle_min_minutes != cfg.nap_idle_min_minutes ||
            cfg_.nap_idle_max_minutes != cfg.nap_idle_max_minutes ||
            cfg_.nap_sleep_min_minutes != cfg.nap_sleep_min_minutes ||
            cfg_.nap_sleep_max_minutes != cfg.nap_sleep_max_minutes ||
            cfg_.wake_minute != cfg.wake_minute || cfg_.sleep_minute != cfg.sleep_minute)
            nap_.Reset(NapReset::Config);
        cfg_ = cfg;
        idle_due_.Clear();
        return true;
    }
    const Config& GetConfig() const { return cfg_; }
    Phase CurrentPhase() const { return phase_; }
    // A resource-delayed scene starts its visual timeline only on admission.
    // The selected nap draw and its independent deadline are not repeated.
    void PresentationStarted(uint32_t now) { phase_at_ = now; }
    uint32_t DrowsyDurationMs() const {
        return phase_ == Phase::NapDrowsy && !manual_nap_ ? kNapDrowsyMs : kNightDrowsyMs;
    }
    // Theatre keeps its missed-opportunity policy; naps have their own deadline.
    void DiscardDueTheatre(uint32_t now, uint32_t random) {
        if (cfg_.theatre)
            idle_due_.DiscardDue(now, [&] { return TheatreDelay(random); });
    }
    // Called also on Runtime paths that return before Step (cue/conversation).
    void MaintainNapSchedule(uint32_t now, uint16_t minute, bool valid,
                             uint32_t random, bool blocked) {
        if (!valid || minute >= 1440) { nap_.Reset(NapReset::ClockInvalid); return; }
        if (!IsDay(minute, cfg_)) { nap_.Reset(NapReset::Night); return; }
        if (!cfg_.naps) return;
        if (phase_ != Phase::Boot && phase_ != Phase::Awake && phase_ != Phase::Theatre)
            return;
        if (!nap_.Armed()) nap_.Arm(now, NapDelay(random));
        if (blocked || phase_ != Phase::Awake) nap_.Defer(now);
    }
    bool NapDue(uint32_t now) const { return nap_.Due(now); }
    NapNotice TakeNapNotice() { return nap_.TakeNotice(); }
    WakeReason CurrentWakeReason() const { return wake_reason_; }
    bool RequestWake(WakeReason why, uint32_t ms) {
        if (why != WakeReason::Touch && why != WakeReason::Word && why != WakeReason::Manual) return false;
        if (phase_ == Phase::NapSleep || phase_ == Phase::NapYawn) {
            wake_reason_ = why;
            Enter(Phase::NapWake, ms);
            return true;
        }
        if (phase_ == Phase::NightSleep || phase_ == Phase::NightYawn) {
            wake_reason_ = why;
            Enter(Phase::NightWake, ms);
            return true;
        }
        return false;
    }
    // An explicit spoken sleep request reuses the existing nap/night
    // phases. Automatic-nap enablement does not block a manual request.
    // The caller must wait for conversation audio to drain before invoking.
    bool RequestSleep(uint32_t ms, uint16_t minute, bool clock_valid) {
        if (!clock_valid || minute >= 1440) return false;
        if (IsDay(minute, cfg_)) {
            if (phase_ == Phase::NapSleep || phase_ == Phase::NapYawn || phase_ == Phase::NapDrowsy) return true;
            nap_.Reset(NapReset::ManualNap);
            manual_nap_ = true;
            Enter(Phase::NapDrowsy, ms);
        } else {
            if (phase_ == Phase::NightSleep || phase_ == Phase::NightDrowsy ||
                phase_ == Phase::NightMessage || phase_ == Phase::NightYawn) return true;
            BeginSilentNight(ms); // do not duplicate the just-finished conversation
        }
        return true;
    }
    void Reset() {
        nap_.Reset(NapReset::Full);
        ResetScene();
    }
    // Conversation, explicit gestures and expression changes reset the scene,
    // not the independent daytime nap deadline.
    void ResetScene() {
        phase_ = Phase::Boot;
        kind_ = Kind::None;
        dream_ = -1;
        idle_due_.Clear();
        phase_at_ = dream_due_ = dream_hide_ = 0;
        night_temp_ms_ = 120000;
        manual_nap_ = silent_night_ = false;
        last_kind_ = Kind::None;
        wake_reason_ = WakeReason::None;
    }
    static bool IsDay(uint16_t minute, const Config& c) {
        if (minute >= 1440) return false;
        return c.wake_minute < c.sleep_minute
            ? (minute >= c.wake_minute && minute < c.sleep_minute)
            : (minute >= c.wake_minute || minute < c.sleep_minute);
    }
    State Step(const Inputs& in) {
        if (!in.clock_valid || in.minute >= 1440) {
            nap_.Reset(NapReset::ClockInvalid);
            ResetScene();
            return Snapshot(in.ms, true);
        }
        const bool day = IsDay(in.minute, cfg_);
        if (!day) nap_.Reset(NapReset::Night);
        if (phase_ == Phase::Boot) {
            if (day) Enter(Phase::Awake, in.ms);
            else if (in.standby && !in.activity) BeginSilentNight(in.ms);
            else Enter(Phase::NightTemporary, in.ms);
            return Snapshot(in.ms, day); // initial sync remains silent
        }
        if (!day) {
            if (phase_ == Phase::NightWake) {
                if (Elapsed(in.ms) >= 2800 && !in.voice_busy) {
                    Enter(Phase::NightTemporary, in.ms);
                    night_temp_ms_ = 60000 + (in.random % 120001); // S3: 1–3 min before resleep
                }
                return Snapshot(in.ms, day);
            }
            if (phase_ != Phase::NightPending && phase_ != Phase::NightDrowsy &&
                phase_ != Phase::NightMessage && phase_ != Phase::NightYawn && phase_ != Phase::NightSleep &&
                phase_ != Phase::NightTemporary) {
                silent_night_ = false; // scheduled bedtime includes its greeting
                Enter(Phase::NightPending, in.ms);
            }
            if (phase_ == Phase::NightPending && in.standby && !in.activity)
                Enter(Phase::NightDrowsy, in.ms);
            else if (phase_ == Phase::NightDrowsy) {
                if (!in.standby || in.activity) Enter(Phase::NightPending, in.ms);
                else if (Elapsed(in.ms) >= DrowsyDurationMs())
                    Enter(silent_night_ ? Phase::NightYawn : Phase::NightMessage, in.ms);
            } else if (phase_ == Phase::NightMessage) {
                if (!in.standby || in.activity) Enter(Phase::NightPending, in.ms);
                else if (Elapsed(in.ms) >= kNightMessageMinMs && !in.voice_busy) Enter(Phase::NightYawn, in.ms);
            } else if (phase_ == Phase::NightYawn) {
                if (!in.standby || in.activity) Enter(Phase::NightPending, in.ms);
                else if (SleepYawnFinished(in)) Enter(Phase::NightSleep, in.ms);
            } else if (phase_ == Phase::NightSleep && (!in.standby || in.activity)) {
                Enter(Phase::NightTemporary, in.ms);
            } else if (phase_ == Phase::NightTemporary) {
                if (!in.standby || in.activity) phase_at_ = in.ms;
                else if (Elapsed(in.ms) >= night_temp_ms_) BeginSilentNight(in.ms);
            }
            return Snapshot(in.ms, day);
        }
        if (phase_ == Phase::NightWake || phase_ == Phase::NightSleep || phase_ == Phase::NightTemporary ||
            phase_ == Phase::NightPending || phase_ == Phase::NightDrowsy ||
            phase_ == Phase::NightMessage || phase_ == Phase::NightYawn) {
            wake_reason_ = WakeReason::Morning;
            Enter(in.standby && !in.activity ? Phase::MorningWake : Phase::Awake, in.ms);
            return Snapshot(in.ms, day);
        }
        MaintainNapSchedule(in.ms, in.minute, in.clock_valid, in.random,
                            !in.standby || in.activity || in.voice_busy ||
                            in.linked_event_pending || in.nap_blocked);
        // 昼寝はタイマーか RequestWake() で起こす。待機状態の揺れでは中断しない。
        if ((!in.standby || in.activity) && phase_ != Phase::NapSleep && phase_ != Phase::NapWake) {
            if (phase_ != Phase::Awake) Enter(Phase::Awake, in.ms);
            idle_due_.Clear();
            return Snapshot(in.ms, day);
        }
        switch (phase_) {
        case Phase::Theatre:
            DiscardDueTheatre(in.ms, in.random);
            if (Elapsed(in.ms) >= TheatreDuration(kind_)) Enter(Phase::Awake, in.ms);
            break;
        case Phase::NapDrowsy:
            if (Elapsed(in.ms) >= DrowsyDurationMs()) Enter(Phase::NapYawn, in.ms);
            break;
        case Phase::NapYawn:
            if (SleepYawnFinished(in)) {
                Enter(Phase::NapSleep, in.ms);
                nap_sleep_ms_ = static_cast<uint32_t>(cfg_.nap_sleep_min_minutes) * 60000 +
                    in.random % ((static_cast<uint32_t>(cfg_.nap_sleep_max_minutes) -
                                  cfg_.nap_sleep_min_minutes) * 60000 + 1);
                dream_due_ = in.ms + DreamWait(in.random >> 4);
            }
            break;
        case Phase::NapSleep:
            if (Elapsed(in.ms) >= nap_sleep_ms_) {
                wake_reason_ = WakeReason::Timer;
                Enter(Phase::NapWake, in.ms);
            }
            else {
                if (dream_ >= 0 && static_cast<int32_t>(in.ms - dream_hide_) >= 0) dream_ = -1;
                if (static_cast<int32_t>(in.ms - dream_due_) >= 0) {
                    dream_ = static_cast<int8_t>(in.random % 9);
                    dream_hide_ = in.ms + 10000;
                    dream_due_ = in.ms + DreamWait(in.random >> 8);
                }
            }
            break;
        case Phase::NapWake:
            if (Elapsed(in.ms) >= 2800 && !in.voice_busy) Enter(Phase::Awake, in.ms);
            break;
        case Phase::MorningWake:
            if (Elapsed(in.ms) >= 2800 && !in.voice_busy) Enter(Phase::Awake, in.ms);
            break;
        case Phase::Awake:
            if (in.voice_busy || in.linked_event_pending) {
                DiscardDueTheatre(in.ms, in.random);
                break;
            }
            if (cfg_.theatre) {
                if (!idle_due_.Armed()) idle_due_.Arm(in.ms, TheatreDelay(in.random));
                if (idle_due_.Due(in.ms)) {
                    const auto last = static_cast<uint8_t>(last_kind_);
                    const auto slot = static_cast<uint8_t>(in.random % (last ? 6 : 7));
                    const auto index = static_cast<uint8_t>(slot + 1 + (last && slot >= last - 1 ? 1 : 0));
                    kind_ = static_cast<Kind>(index);
                    last_kind_ = kind_;
                    Enter(Phase::Theatre, in.ms);
                    idle_due_.Clear();
                    // Theatre retains priority; the single nap draw waits.
                    DiscardDueTheatre(in.ms, in.random);
                    nap_.Defer(in.ms);
                    return Snapshot(in.ms, day);
                }
            }
            if (cfg_.naps && !in.nap_blocked) {
                if (nap_.Due(in.ms)) {
                    nap_.Consume();
                    if ((in.random % 100) < cfg_.nap_chance) {
                        manual_nap_ = false;
                        Enter(Phase::NapDrowsy, in.ms);
                        return Snapshot(in.ms, day, NapDraw::Won);
                    }
                    return Snapshot(in.ms, day, NapDraw::Missed);
                }
            }
            break;
        default: break;
        }
        return Snapshot(in.ms, day);
    }
    static uint32_t TheatreDuration(Kind kind) {
        switch (kind) {
        case Kind::Hungry: return 4000;
        case Kind::Stretch: return 3600;
        case Kind::Yawn: return 3500;
        default: return 2800;
        }
    }
private:
    void BeginSilentNight(uint32_t now) {
        silent_night_ = true;
        Enter(Phase::NightDrowsy, now);
    }
    bool SleepYawnFinished(const Inputs& in) const {
        const auto elapsed = Elapsed(in.ms);
        return elapsed >= kSleepYawnMs &&
               (in.sleep_home_ready || elapsed >= kSleepYawnMs + kSleepSettleMaxMs);
    }
    uint32_t TheatreDelay(uint32_t random) const {
        return static_cast<uint32_t>(cfg_.theatre_min_seconds) * 1000 +
            random % ((static_cast<uint32_t>(cfg_.theatre_max_seconds) -
                       cfg_.theatre_min_seconds) * 1000 + 1);
    }
    uint32_t NapDelay(uint32_t random) const {
        return static_cast<uint32_t>(cfg_.nap_idle_min_minutes) * 60000 +
            random % ((static_cast<uint32_t>(cfg_.nap_idle_max_minutes) -
                       cfg_.nap_idle_min_minutes) * 60000 + 1);
    }
    static uint32_t DreamWait(uint32_t r) { return 15000 + r % 45001; }
    void Enter(Phase phase, uint32_t now) {
        phase_ = phase;
        phase_at_ = now;
        kind_ = phase == Phase::Theatre ? kind_ : Kind::None;
        dream_ = -1;
        idle_due_.Clear();
    }
    uint32_t Elapsed(uint32_t now) const { return now - phase_at_; }
    State Snapshot(uint32_t now, bool day, NapDraw draw = NapDraw::None) const {
        return {phase_, kind_, dream_, now - phase_at_, day, wake_reason_, draw};
    }
    Config cfg_{};
    Phase phase_ = Phase::Boot;
    Kind kind_ = Kind::None;
    Kind last_kind_ = Kind::None;
    int8_t dream_ = -1;
    WakeReason wake_reason_ = WakeReason::None;
    uint32_t phase_at_ = 0;
    events::EventScheduler::Deadline idle_due_;
    NapSchedule nap_;
    uint32_t nap_sleep_ms_ = 0, dream_due_ = 0, dream_hide_ = 0;
    uint32_t night_temp_ms_ = 120000;
    bool manual_nap_ = false, silent_night_ = false;
};

} // namespace stackchan::stage1
