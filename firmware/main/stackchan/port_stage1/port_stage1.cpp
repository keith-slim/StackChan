// Stage-1 orchestration and persistent settings; no Gemini protocol changes.
#include "port_stage1.h"
#include <stackchan/config/low_battery.h>
#include "tracking_controller.h"
#include "perception_test.h"
#include <hal/board/stackchan_perception.h>
#include <mutex>
#include <sdkconfig.h>
#include <wifi_manager.h>
#include "stage1_clock.h"
#include "rest_face.h"
#include "dream_face.h"
#include "dream_context.h"
#include "dream_remark_memory.h"
#include "thinking_face.h"
#include "listening_nod.h"
#include "avatar_config.h"
#include "voice_settings.h"
#include "voice_client.h"
#include <stackchan/speech_mouth.h>
#include "quiet_mode.h"
#include "quiet_mark.h"
#include "environment.h"
#include "weather_face.h"
#include "../core/stackchan_runtime.h"
#include "../services/settings/settings_manager.h"
#include "resource_manager.h"
#include "scene_controllers.h"
#include "speech_effects.h"
#include "../controllers/lighting/lighting_controller.h"
#include "../controllers/subtitle/subtitle_controller.h"
#include "../controllers/presentation_lease.h"
#include <stackchan/avatar/skins/default/default.h>
#include <stackchan/avatar/face_snapshot.h>
#include <stackchan/avatar/decorators/decorators.h>
#include <application.h>
#include <stackchan/stackchan.h>
#include <hal/hal.h>
#include <lvgl.h>
#include <esp_lvgl_port.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <esp_err.h>
#include <atomic>
#include <algorithm>
#include <ctime>
#include <cstring>
#include <memory>
#include <optional>
#include <cmath>


namespace stackchan::stage1 {
namespace {
std::atomic<bool> enabled{false};
// State transitions and browser ownership are serialized by LVGL. The
// vision worker reads only the atomic phase and a short config snapshot.
std::atomic<DetectionTestState> detection_test_state{DetectionTestState::Idle};
std::mutex detection_test_config_mutex;
DetectionTestConfig detection_test_config;
bool detection_test_loaded=false;
uint32_t detection_test_owner=0, detection_test_refresh=0, detection_test_revision=0;
bool detection_test_end_queued=false, detection_test_hold_pending=false;
uint32_t detection_test_state_since=0;
// Read by the audio/WebSocket task without touching Stage1's LVGL-owned clock.
std::atomic<uint16_t> registered_wake_minute{6 * 60};
std::atomic<bool> idle{false};
std::atomic<bool> interrupted{false};
std::atomic<bool> manual_motion{false};
std::atomic<bool> manual_led{false};
// Keep manual/explicit requests newer than the current speech turn visible
// even after Update consumes the original one-shot interruption flags.
std::atomic<uint32_t> speech_motion_epoch{0};
std::atomic<uint32_t> speech_led_epoch{0};
std::atomic<bool> owns_auto{false};
std::atomic<int> queued_cue{-1};
StackChanRuntime event_runtime;
PresentationLease display_face{events::ServiceOwner::ExpressionPresentation, SceneEvent::kFace};
auto& manual_sleep = event_runtime.manual_sleep;
auto& automatic_events = event_runtime.automatic_events;
TrackingController tracking_controller(speech_motion_epoch);
// LVGL is owned by Update(). Head pad/voice tasks only set these flags.
std::atomic<uint8_t> wake_intents{0}; // touch=1, wake word=2, manual test=4
std::atomic<bool> sleep_wake_eligible{false};
std::atomic<bool> wake_reply_prepare_allowed{false};
std::atomic<bool> wake_reply_play_allowed{false};
std::atomic<bool> wake_sequence_active{false};
// Manual Web voice test requested during sleep: wake first, then speak with
// the awake face instead of speaking over the sleep face and waking after.
PendingAnnouncement pending_voice_test;
// Visual release can precede physical/child cleanup. Keep automatic admission
// blocked until the exact WakeUp lifecycle is terminal.
std::atomic<bool> wake_cleanup_active{false};
constexpr const char* LOG_TAG = "STAGE1";



// Scene-specific payload only. The shared voice manager owns the dependency,
// completion receipt, deadline and release of the linked event.
avatar_dream::Motif dream_remark_motif = avatar_dream::Motif::None;
avatar_dream::RemarkMemory completed_dream;

std::atomic<bool> dream_remark_cancel_requested{false};
void CancelDreamRemark(const char* reason = "interrupted", bool keep_completed = false) {
    voice::CancelFollowup(reason);
    dream_remark_motif = avatar_dream::Motif::None;
    dream_remark_cancel_requested.store(false);
    if (!keep_completed) completed_dream.Clear();
}
// Capture the result of the exact accepted sleep event before releasing its
// dream lock, including a completed receipt just before the timer wake.
void FinishNapSpeech(const voice::Settings& config, uint32_t now) {
    SpeechEventResult result = SpeechEventResult::Pending;
    SpeechEventReceipt receipt;
    if (voice::FinishSleep(config, now, &result, &receipt) == voice::Kind::SleepTalk) {
        const auto motif = avatar_dream::TalkMotif();
        if (result == SpeechEventResult::Completed) {
            auto text = Application::GetInstance().TakeCompletedSleepTranscript(receipt);
            completed_dream.Remember(motif, std::move(text));
        }
        Application::GetInstance().DiscardSleepTranscript(receipt);
        avatar_dream::EndTalk();
    }
}
// The scene chooses the utterance and dream context; voice_client owns
// queueing, audio lifecycle, completion/retry timing, and error rearming.
void VoiceTick(Phase old_phase, const State& state, uint32_t now, events::Token scene) {
    const auto* config = voice::Current();
    const bool entered = old_phase != state.phase;
    if (entered) {
        if (old_phase == Phase::NapSleep) voice::LeaveNap();
        voice::SceneChanged(state.phase, now);
    }
    if (!config) return;
    const bool quiet = quiet_mode::Active();
    if (quiet) {
        if (voice::SleepActive()) avatar_dream::EndTalk();
        voice::Quiet();
    }
    if (entered) {
        switch (state.phase) {
        case Phase::NightMessage:
            if (config->bedtime[0]) voice::QueueScene(voice::Kind::Bedtime, scene);
            break;
        case Phase::MorningWake:
            if (config->morning[0]) voice::QueueScene(voice::Kind::Morning, scene);
            break;
        case Phase::NapWake:
        case Phase::NightWake:
            if (state.wake_reason == WakeReason::Touch && config->touch[0])
                voice::QueueScene(voice::Kind::Touch, scene);
            else if (!quiet && state.wake_reason == WakeReason::Timer && config->timer[0])
                voice::QueueScene(voice::Kind::Timer, scene);
            // Wake-word speech belongs to Xiaozhi; never queue a duplicate.
            break;
        case Phase::NapSleep:
            if (!quiet) voice::EnterNap(*config, now);
            break;
        default: break;
        }
    }
    voice::TickScene(*config, state.phase, now);
    if (state.phase != Phase::NapSleep || quiet) return;

    // During a nap, completion or send failure rearms the same voice kind.
    voice::ResumeNap(*config, now);
    FinishNapSpeech(*config, now);
    if (voice::IsBusy()) {
        voice::DiscardDueSleep(*config, now);
        return;
    }

    // Dream utterances take priority and are tied to the currently visible motif.
    if (voice::Due(voice::Kind::SleepTalk, now)) {
        const auto motif = avatar_dream::BeginTalk();
        char prompt[513];
        std::snprintf(prompt, sizeof(prompt), "%s", config->sleep_talk_prompt);
        if (const char* name = avatar_dream::Name(motif)) {
            const size_t used = std::strlen(prompt);
            std::snprintf(prompt + used, sizeof(prompt) - used,
                          "\n見ている夢は「%s」です。この夢に合った寝言にしてください。", name);
        } else {
            const size_t used = std::strlen(prompt);
            std::snprintf(prompt + used, sizeof(prompt) - used,
                          "\n特定の夢や以前の夢の内容に関連づけず");
        }
        if (voice::RequestSleep(voice::Kind::SleepTalk, *config, prompt, now, scene)) {
            ESP_LOGI(LOG_TAG, "[SPEECH] kind=sleep_talk phase=requested dream=%s",
                     avatar_dream::Name(motif) ? avatar_dream::Name(motif) : "なし");
            // Sleep talk won this tick; any simultaneous snore is discarded.
            voice::DiscardDueSleep(*config, now);
            return;
        }
        avatar_dream::EndTalk();
    }
    if (voice::Due(voice::Kind::Snore, now))
        voice::RequestSleep(voice::Kind::Snore, *config, config->snore, now, scene);
}
uint32_t last_status_log_at = 0;
bool status_logged = false;

enum class Cue : int { Nod, ShakeHead, TiltHead, Happy, Surprise, Shy, Count };
const char* const cue_names[] = {"nod", "shake_head", "tilt_head", "happy_move", "surprise_move", "shy_move"};

// Stable across Runtime resets: a stopping scene may still own a physical
// command. Clock retains the only schedule and phase-transition policy.
struct SceneLeaseState {
    events::Token token;
    events::Token predecessor; // retained across asynchronous scene handoff
    MotionCompletion motion;
    bool cleaned = false;
    bool handoff = false;
    std::optional<State> pending;
    std::atomic<bool> pending_active{false};
    ManualScenePending manual; // admitted manual sleep awaiting resources
    void ClearPending() {
        pending.reset(); predecessor = {}; pending_active.store(false);
        manual.Clear();
    }
    // Interrupt/reset paths: a protected manual scene survives; only
    // scene start, deadline expiry, Stop and low battery clear it.
    bool DropPending(uint32_t now) {
        if (manual.Protected(now)) return false;
        ClearPending();
        return true;
    }
    void Defer(const State& state, uint32_t now, bool manual_admitted = false) {
        if (manual_admitted) manual.Arm(now);
        else if (manual.Active() && pending && pending->phase != state.phase)
            manual.Clear(); // superseded by a different deferred scene
        pending = state;
        pending_active.store(true);
    }
    template<class Work>
    void TrackMotion(StackChan& sc, uint32_t now, Work work) {
        auto& m = sc.motion();
        const auto yaw = m.yawServo().getCommandRevision();
        const auto pitch = m.pitchServo().getCommandRevision();
        work();
        motion.CaptureChanged(m, now, yaw, pitch);
    }
};
SceneLeaseState scene_lease;

struct Runtime {
    TheatreController theatre;
    events::Token theatre_token;
    bool scene_face_saved = false;
    avatar::FaceSnapshot saved_face;
    // The S3 conversation face owns only visuals; stage-1 still owns
    // scheduling, servo actions, sleep and the existing chat/audio flow.
    ConversationFaceController conversation;
    Clock schedule;
    Phase phase = Phase::Boot;
    Kind kind = Kind::None;
    uint32_t phase_at = 0;
    uint32_t last_draw_at = 0;
    SceneMotionController scene_motion;
    SleepController sleep;
    NightBacklightController night_backlight;
    bool led_held = false;
    bool own_face = false;
    bool own_led = false;
    bool cue_active = false;
    events::Token cue_event;
    Cue cue = Cue::Nod;
    uint32_t cue_at = 0;
    uint8_t cue_step = 0;
    uint32_t last_sleep_elapsed = 0;
    bool waking_from_sleep = false;
    uint32_t own_speech = 0; // exact displayed caption revision
    WakeReason last_wake_reason = WakeReason::None;
    // Restore the visibility of the existing avatar features after the
    // S3 Startled overlay, without modifying their expression or geometry.
    bool startled_face_active = false;
    bool startled_left_visible = true;
    bool startled_right_visible = true;
    bool startled_mouth_visible = true;
    // Theatre/actions keep their final position; sleep retains prior behaviour.
    uint32_t theatre_motion_protect_until = 0;
    std::unique_ptr<AvatarRestFace> rest;
    std::unique_ptr<AvatarDreamFace> dream;
    std::unique_ptr<AvatarQuietMark> quiet_mark;
    std::unique_ptr<AvatarWeatherFace> weather_face;
    uint32_t environment_poll_at = 0;

    // All LVGL work stays in Update's existing display lock. The source
    // mouth is the original DefaultAvatar or the S3-style rest face.
    void SyncQuietMark(StackChan& sc, bool visible) {
        if (!visible) { quiet_mark.reset(); return; }
        lv_obj_t* mouth = rest ? rest->MouthObject() :
            static_cast<avatar::DefaultMouth&>(sc.avatar().mouth()).getObject();
        if (!mouth) { quiet_mark.reset(); return; }
        if (!quiet_mark)
            quiet_mark = std::make_unique<AvatarQuietMark>(lv_screen_active());
        quiet_mark->Render(mouth);
    }

    // The weather badge does not overlap the speech bubble and stays visible.
    // Only the face-level temperature decoration (scarf or heat drops) yields
    // while the actual bubble is visible, including subtitle review after
    // audio playback ends.
    void SyncWeather(StackChan& sc, uint32_t now, bool suppress_comfort) {
        auto appearance = environment::ReadAppearance();
        const auto& bubble = sc.avatar().getKeyElements().speechBubble;
        if (!appearance.visible) {
            weather_face.reset();
            return;
        }
        const bool bubble_overlaps_cold = bubble && bubble->getVisible() &&
                                          appearance.comfort == weather::Comfort::Cold;
        if (suppress_comfort || bubble_overlaps_cold)
            appearance.comfort = weather::Comfort::None;
        if (!weather_face)
            weather_face = std::make_unique<AvatarWeatherFace>(lv_screen_active());
        weather_face->Render(appearance, now);
    }

    void RestoreNightBacklight() { night_backlight.RestoreNightBacklight(); }
    void TickNightBacklight(uint32_t now) { night_backlight.TickNightBacklight(now, phase); }
    static bool Sleeping(Phase p) {
        return p == Phase::NapSleep || p == Phase::NightSleep;
    }
    static bool SleepYawn(Phase p) {
        return p == Phase::NapYawn || p == Phase::NightYawn;
    }
    static bool SleepPreparing(Phase p) {
        return p == Phase::NapDrowsy || p == Phase::NightDrowsy ||
               p == Phase::NightMessage || SleepYawn(p);
    }
    static uitk::Vector2i Home(motion::Motion& motion) { return SleepController::Home(motion); }
    void MoveSleepHome(motion::Motion& motion, int numerator, int denominator,
                       uint32_t duration, uint32_t now, events::Token event) {
        sleep.MoveSleepHome(motion, numerator, denominator, duration, now, phase, event);
    }
    void TickNapDoze(StackChan& sc, uint32_t elapsed, uint32_t now) {
        sleep.TickNapDoze(sc, elapsed, now, scene_motion.Held(), schedule.DrowsyDurationMs(), scene_lease.token);
    }
    void TickSleepYawn(StackChan& sc, uint32_t elapsed, uint32_t now) {
        sleep.TickSleepYawn(sc, elapsed, now, scene_motion.Held(), scene_lease.token);
    }
    bool SleepHomeReady(StackChan& sc, uint32_t now) {
        return sleep.SleepHomeReady(sc, now, phase, phase_at, scene_motion.Held());
    }
    void TickWake(StackChan& sc, uint32_t elapsed) {
        sleep.TickWake(sc, elapsed, scene_motion.Held(), phase, scene_motion, scene_lease.token);
    }
    static bool Auto(Phase p) {
        return p == Phase::Theatre || p == Phase::NapDrowsy || p == Phase::NapYawn ||
               p == Phase::NapSleep || p == Phase::NapWake || p == Phase::NightDrowsy ||
               p == Phase::NightMessage || p == Phase::NightYawn || p == Phase::NightSleep ||
               p == Phase::NightWake || p == Phase::MorningWake;
    }
    void EndConversation(StackChan& sc) {
        conversation.End(sc);
        ReleaseDisplayFace(FaceLeaseOwner::Conversation);
    }
    void FinishInterruptedCue(uint32_t now) {
        cue_active = false;
        if (cue_event) event_runtime.manager.Complete(cue_event, now, events::Result::Canceled);
        cue_event = {};
    }
    void BeginConversation(StackChan& sc, ConversationPose pose, uint32_t now) {
        if (pose == ConversationPose::None) { EndConversation(sc); return; }
        if (conversation.Pose() == pose) return;
        if (!conversation.Saved()) {
            if (phase == Phase::NightSleep || phase == Phase::NightTemporary)
                ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] reset source=conversation_pose phase=%d pose=%d",
                         static_cast<int>(phase), static_cast<int>(pose));
            RestoreNightBacklight();
            Release(sc, true);
            sc.prepareFaceTakeover();
            FinishInterruptedCue(now);
            queued_cue.store(-1);
            phase = Phase::Boot;
            // A deferred manual sleep retries after this conversation;
            // resetting the clock here would drop the explicit request.
            if (!scene_lease.manual.Protected(now)) schedule.ResetScene();
            if (!AcquireDisplayFace(FaceLeaseOwner::Conversation)) return;
            conversation.Capture(sc);
        }
        conversation.SetPose(pose, now);
    }
    void ClearVisuals() {
        last_draw_at = 0;
        dream.reset();
        rest.reset();
        avatar_dream::End();
    }
    static void LogTheatre(const char* phase, Kind kind, events::Token token) {
        const char* name = "小芝居";
        switch (kind) {
            case Kind::Sneeze: name = "くしゃみ"; break;
            case Kind::Hiccup: name = "しゃっくり"; break;
            case Kind::Hungry: name = "おなかがすいた"; break;
            case Kind::Stretch: name = "伸び"; break;
            case Kind::Idea: name = "ひらめき"; break;
            case Kind::Shy: name = "てれ"; break;
            case Kind::Yawn: name = "あくび"; break;
            case Kind::None: break;
        }
        ESP_LOGI(LOG_TAG, "[THEATRE] phase=%s managed_id=%u name=%s", phase,
                 static_cast<unsigned>(token.generation), name);
    }
    void ReleaseRaw(StackChan& sc, bool restore) {
        if (phase == Phase::Theatre && own_face) LogTheatre("ended", kind, theatre_token);
        // Releasing a sleep scene must restore other LED owners as well.
        GetHAL().setSleepRgbBlackout(false);
        // Also covers explicit activity/gesture interruptions which do not
        // pass through Begin(), so night sleep never leaves the LCD dark.
        RestoreNightBacklight();
        if (own_speech) { sc.avatar().clearSpeechIfCurrent(own_speech); own_speech = 0; }
        ClearVisuals();
        if (scene_lease.token.type == events::Id(events::EventType::WakeUp) &&
            event_runtime.manager.Status(scene_lease.token.type) != events::State::Idle)
            wake_cleanup_active.store(true);
        wake_sequence_active.store(false);
        if (startled_face_active) {
            sc.avatar().leftEye().setVisible(startled_left_visible);
            sc.avatar().rightEye().setVisible(startled_right_visible);
            sc.avatar().mouth().setVisible(startled_mouth_visible);
            startled_face_active = false;
        }
        if (scene_face_saved && restore) saved_face.Restore(sc.avatar());
        scene_face_saved = false;
        if (own_led && !led_held && restore) {
            sc.leftNeonLight().setColor(0,0,0);
            sc.rightNeonLight().setColor(0,0,0);
        }
        // Theatre and explicit gestures finish at their final servo position.
        // Restore only the existing sleep/wake sequence when not overridden.
        if (SleepPreparing(phase) || Sleeping(phase)) sc.motion().cancelTimedMove();
        scene_motion.Release(sc.motion(), restore, scene_lease.token ? scene_lease.token : cue_event);
        own_face = own_led = false;
        sleep.ResetYawn();
        owns_auto.store(false);
    }
    void Release(StackChan& sc, bool restore) {
        scene_lease.DropPending(GetHAL().millis());
        if (scene_lease.token) {
            const uint32_t now = GetHAL().millis();
            scene_lease.TrackMotion(sc, now, [&] { ReleaseRaw(sc, restore); });
            scene_lease.cleaned = true;
            scene_lease.handoff = false;
            event_runtime.manager.Complete(scene_lease.token, now, events::Result::Canceled);
        } else ReleaseRaw(sc, restore);
    }
    void Begin(StackChan& sc, Phase next, Kind next_kind, uint32_t now, events::Token token = {}) {
        if (phase == next && kind == next_kind) return;
        if (next != Phase::NightSleep) RestoreNightBacklight();
        if ((SleepPreparing(phase) || Sleeping(phase)) &&
            !SleepPreparing(next) && !Sleeping(next)) {
            sc.motion().cancelTimedMove();
            sleep.ResetYawn();
        }
        // Preserve the pre-automation face/pose across a multi-step night/nap scene.
        const bool continuing = own_face && Auto(next);
        // Face takeover is performed before managed admission.
        if (own_speech) { sc.avatar().clearSpeechIfCurrent(own_speech); own_speech = 0; }
        if (continuing) {
            if (phase == Phase::Theatre) LogTheatre("ended", kind, theatre_token);
            ClearVisuals();
        } else ReleaseRaw(sc, true);
        if (next == Phase::NapWake || next == Phase::NightWake) {
            waking_from_sleep = Sleeping(phase);
            last_sleep_elapsed = now - phase_at;
        }
        if (!Sleeping(next)) {
            // A continuous sleep-to-wake sequence does not pass Release().
            if (Sleeping(phase)) GetHAL().setSleepRgbBlackout(false);
        }
        phase = next;
        kind = next_kind;
        phase_at = now;
        if (next == Phase::NightSleep) night_backlight.Arm(now);
        if (!Auto(next)) return;
        // Preserve the complete baseline once across a multi-phase scene.
        if (!continuing) {
            saved_face = avatar::FaceSnapshot::Capture(sc.avatar());
            scene_face_saved = true;
        }
        own_face = true;
        owns_auto.store(true);
        scene_motion.SetRestore(next != Phase::Theatre);
        if (next == Phase::Theatre) theatre_motion_protect_until = now + 3000;
        if (next == Phase::NapWake || next == Phase::NightWake ||
            next == Phase::MorningWake) {
            sleep.ResetWake();
            wake_sequence_active.store(true);
        }
        auto& av = sc.avatar();
        auto& motion = sc.motion();
        // Autonomous motion never overrides a retained explicit neck position.
        auto move = [&](int yaw, int pitch, int speed) {
            if (scene_motion.Held()) return;
            scene_motion.Acquire(motion);
            motion.moveWithSpeed(yaw, pitch, speed, token);
        };
        auto move_relative = [&](int yaw_delta, int pitch_delta, int speed) {
            if (scene_motion.Held()) return;
            const auto origin = motion.getCurrentAngles();
            scene_motion.AcquireAt(origin);
            motion.moveRelativeFrom(origin, yaw_delta, pitch_delta, speed, token);
        };
        auto say = [&](const char* words) {
            // Existing StackChan has a visual speech bubble. Keep its
            // transport untouched; this is not an extra TTS worker.
            if (!words || !*words) return;
            av.setSpeech(words);
            own_speech = av.speechRevision();
        };
        auto color = [&](uint8_t r,uint8_t g,uint8_t b) {
            if (led_held) return;
            own_led = true;
            sc.leftNeonLight().setColor(r,g,b);
            sc.rightNeonLight().setColor(r,g,b);
        };
        if (next == Phase::Theatre) {
            theatre_token = token;
            LogTheatre("started", next_kind, theatre_token);
            switch(next_kind) {
            case Kind::Sneeze: av.setEmotion(avatar::Emotion::Doubt); move_relative(0,-90,250); color(55,55,75); break;
            case Kind::Hiccup: av.setEmotion(avatar::Emotion::Doubt); move_relative(0,30,200); color(60,50,30); break;
            case Kind::Hungry: av.setEmotion(avatar::Emotion::Sad); move_relative(0,-70,120); color(45,25,10); break;
            case Kind::Stretch: av.setEmotion(avatar::Emotion::Sleepy); move_relative(0,90,120); color(70,60,40); break;
            case Kind::Idea: av.setEmotion(avatar::Emotion::Happy); move_relative(50,70,160); color(100,90,20); break;
            case Kind::Shy: av.setEmotion(avatar::Emotion::Happy); move_relative(110,30,130); color(100,30,60); break;
            case Kind::Yawn: av.setEmotion(avatar::Emotion::Sleepy); color(45,45,65); break;
            default: break;
            }
        } else if (next == Phase::NapDrowsy || next == Phase::NightDrowsy) {
            av.setEmotion(avatar::Emotion::Sleepy);
            sleep.ResetDoze();
            if (!scene_motion.Held()) {
                sleep.SetOrigin(motion.getCurrentAngles());
                scene_motion.AcquireAt(sleep.Origin());
                sleep.ResetYawn();
                // Identical movement for nap and night, scaled to this scene's time.
                MoveSleepHome(motion, 2, 3, schedule.DrowsyDurationMs() - 300, now, token);
            }
            color(28,18,20);
            ESP_LOGI(LOG_TAG, "sleep action: drowsy");
        } else if (next == Phase::NightMessage) {
            av.setEmotion(avatar::Emotion::Sleepy);
            if (!scene_motion.Held()) MoveSleepHome(motion, 5, 6, kNightMessageMinMs - 300, now, token);
            say(voice::Current() ? voice::Current()->bedtime : "そろそろ寝るね。おやすみなさい。");
            color(28,18,20);
            ESP_LOGI(LOG_TAG, "S3 bedtime message");
        } else if (next == Phase::NapYawn || next == Phase::NightYawn) {
            av.setEmotion(avatar::Emotion::Sleepy);
            if (!scene_motion.Held()) {
                scene_motion.Acquire(motion);
                const auto home = Home(motion);
                const auto limit = motion.pitchServo().getAngleLimit();
                sleep.ResetYawn();
                motion.yawServo().moveWithDuration(home.x, kSleepYawnMs - 500, now, token);
                // Keep the downward yawn gesture on both sleep paths.
                const int dip = uitk::clamp(motion.getCurrentPitchAngle() - 85, limit.x, limit.y);
                motion.pitchServo().moveWithDuration(dip, 1000, now, token);
            }
            ESP_LOGI(LOG_TAG, "sleep action: yawn");
        } else if (Sleeping(next)) {
            av.setEmotion(avatar::Emotion::Sleepy);
            scene_motion.Acquire(motion);
            // All sleep entry paths have completed the preparation/yawn.
            // Never launch a fresh fast home command after the sleeping face.
            motion.cancelTimedMove();
            sleep.ResetYawn();
            // S3 sleep state: all 12 neck LEDs must be dark. Explicit sleep
            // overrides any colour left by an earlier autonomous animation.
            own_led = true;
            led_held = false;
            sc.leftNeonLight().setColor(0, 0, 0);
            sc.rightNeonLight().setColor(0, 0, 0);
            GetHAL().setSleepRgbBlackout(true);
            ESP_LOGI(LOG_TAG, "sleep action: settled; LEDs off");
            if (next == Phase::NapSleep) {
                completed_dream.Clear();
                avatar_dream::Begin();
            }
        } else if (next == Phase::NapWake || next == Phase::NightWake) {
            // S3 DayNap wake: briefly show the popping sleeping bubble, then
            // the crossed-eye Startled face and source-specific greeting.
            last_wake_reason = schedule.CurrentWakeReason();
            av.setEmotion(avatar::Emotion::Neutral);
            startled_left_visible = av.leftEye().getVisible();
            startled_right_visible = av.rightEye().getVisible();
            startled_mouth_visible = av.mouth().getVisible();
            av.leftEye().setVisible(false);
            av.rightEye().setVisible(false);
            av.mouth().setVisible(false);
            startled_face_active = true;
            // Caption only when the greeting policy pairs it with
            // scheduled audio (speech_face_policy.h). Touch subtitles
            // are audio-paced; manual test wake is silent.
            if (GreetingFor(last_wake_reason, quiet_mode::Active()) == WakeGreeting::CaptionAudio) {
                const auto* cfg = voice::Current();
                say(PhraseFor(last_wake_reason) == GreetingPhrase::WakeWord
                        ? (cfg ? cfg->wake_word : "あ、呼んだ？ 聞いてるよ。")
                        : (cfg ? cfg->timer : "よく寝た。そろそろ起きるね。"));
            }
            if (!scene_motion.Held()) {
                scene_motion.Acquire(motion);
                motion.moveRelativeFrom(motion.getCurrentAngles(), 0, 150, 330, token);
            }
            color(90,80,65);
            ESP_LOGI(LOG_TAG, "S3 wake: reason=%d", static_cast<int>(last_wake_reason));
        } else if (next == Phase::MorningWake) {
            // S3 scheduled morning is NOT a startled wake. It starts sleepy,
            // then returns to the normal face with the morning greeting.
            av.setEmotion(avatar::Emotion::Sleepy);
            say(voice::Current() ? voice::Current()->morning : "おはよう。今日もよろしくね。");
            if (!scene_motion.Held()) {
                scene_motion.Acquire(motion);
                motion.moveRelativeFrom(motion.getCurrentAngles(), 0, 90, 170, token);
            }
            color(65,48,28);
            ESP_LOGI(LOG_TAG, "S3 morning: sleepy face and greeting");
        }
    }
    void Draw(StackChan& sc, const State& s) {
        const bool asleep = Sleeping(s.phase);
        const bool startled_wake = s.phase == Phase::NapWake || s.phase == Phase::NightWake;
        const bool yawn = s.phase == Phase::NapYawn || s.phase == Phase::NightYawn ||
                          (s.phase == Phase::Theatre && s.kind == Kind::Yawn);
        if (asleep || yawn || startled_wake) {
            if (!rest) {
                // The caption belongs to DefaultAvatar's panel. Keep the
                // full-screen sleep mask in that same parent so the real
                // speech bubble can be raised above it during snores/talk.
                auto& avatar = static_cast<avatar::DefaultAvatar&>(sc.avatar());
                rest = std::make_unique<AvatarRestFace>(avatar.getPanel()->get());
            }
            if (startled_wake && waking_from_sleep && s.phase_elapsed_ms < 240)
                rest->RenderWakePop(last_sleep_elapsed, s.phase_elapsed_ms);
            else {
                const uint8_t sleep_sound =
                    s.phase == Phase::NapSleep ? voice::SleepSoundPlaying() : 0;
                // Any speech over the sleep face (snore, sleep-talk, or a
                // standalone announcement that started during nap) reuses
                // the same speaker PCM level; the overlay mouth is the one
                // actually visible, not the avatar mouth underneath.
                const uint32_t mouth_now = GetHAL().millis();
                const bool speaking = sleep_sound != 0 || speech_mouth::Fresh(mouth_now);
                const uint8_t mouth = speaking ? speech_mouth::Opening(mouth_now) : 0;
                rest->Render(startled_wake ? AvatarRestPose::Startled :
                             asleep ? AvatarRestPose::Sleeping : AvatarRestPose::Yawning,
                             speaking, mouth, s.phase_elapsed_ms,
                             speaking);
            }
        } else rest.reset();
        if (s.phase == Phase::NapSleep || (s.phase == Phase::Theatre &&
             (s.kind == Kind::Hungry || s.kind == Kind::Idea))) {
            if (!dream) dream = std::make_unique<AvatarDreamFace>(lv_screen_active());
            if (s.phase == Phase::NapSleep) dream->Render(s.phase_elapsed_ms);
            else if (s.kind == Kind::Hungry) dream->RenderMotif(2);
            else dream->RenderIdeaBulb(s.phase_elapsed_ms);
        } else dream.reset();
    }
    void BeginCue(StackChan& sc, Cue request, uint32_t now, events::Token event) {
        // The caller has released the previous visual owner before admission.
        cue = request;
        cue_at = now;
        cue_step = 0;
        cue_active = true;
        owns_auto.store(true);
        // A live conversation owns the face/LED; gestures only move the neck.
        own_face = idle.load();
        if (own_face) {
            saved_face = avatar::FaceSnapshot::Capture(sc.avatar());
            scene_face_saved = true;
        }
        auto& motion = sc.motion();
        scene_motion.Capture(motion.getCurrentAngles());
        scene_motion.SetRestore(false);
        ESP_LOGI(LOG_TAG, "servo action begin: %s face=%d", cue_names[static_cast<int>(request)], own_face);
        auto preset = [&](int delta_yaw, int delta_pitch, int speed, avatar::Emotion face,
                          uint8_t r, uint8_t g, uint8_t b) {
            if (own_face) sc.avatar().setEmotion(face);
            motion.moveRelativeFrom(scene_motion.Saved(), delta_yaw, delta_pitch, speed, event);
            event_runtime.controllers.gesture.Capture(motion, now);
            if (own_face && !led_held) {
                own_led = true;
                sc.leftNeonLight().setColor(r,g,b);
                sc.rightNeonLight().setColor(r,g,b);
            }
        };
        switch (request) {
        // Both actions return to the same position they started at.
        case Cue::Nod: preset(kTestNod.yaw,kTestNod.pitch,kTestNod.speed,avatar::Emotion::Neutral,40,50,70); break;
        case Cue::ShakeHead: preset(kTestShakeLeft.yaw,kTestShakeLeft.pitch,kTestShakeLeft.speed,avatar::Emotion::Doubt,50,50,60); break;
        case Cue::TiltHead: preset(kTestTilt.yaw,kTestTilt.pitch,kTestTilt.speed,avatar::Emotion::Doubt,75,65,35); break;
        case Cue::Happy: preset(kTestHappy.yaw,kTestHappy.pitch,kTestHappy.speed,avatar::Emotion::Happy,110,30,65); break;
        case Cue::Surprise:
            // Fast upward startle; clamp in MoveRelative protects the neck.
            preset(kTestSurprise.yaw,kTestSurprise.pitch,kTestSurprise.speed,avatar::Emotion::Neutral,100,100,100);
            if (own_face) {
                // S3 AvatarRestPose::Startled: crossed eyes, sweat and
                // dedicated mouth. Hide the normal face underneath it.
                startled_left_visible = sc.avatar().leftEye().getVisible();
                startled_right_visible = sc.avatar().rightEye().getVisible();
                startled_mouth_visible = sc.avatar().mouth().getVisible();
                sc.avatar().leftEye().setVisible(false);
                sc.avatar().rightEye().setVisible(false);
                sc.avatar().mouth().setVisible(false);
                startled_face_active = true;
                rest = std::make_unique<AvatarRestFace>(lv_screen_active());
                rest->Render(AvatarRestPose::Startled, false, 0, 0);
            }
            break;
        case Cue::Shy: preset(kTestShy.yaw,kTestShy.pitch,kTestShy.speed,avatar::Emotion::Happy,90,35,55); break;
        default: break;
        }
    }
    void TickCue(StackChan& sc, uint32_t now) {
        const uint32_t elapsed = now - cue_at;
        auto& motion = sc.motion();
        if (cue == Cue::ShakeHead) {
            // Two complete left/right sweeps, then the exact starting target.
            if (cue_step < 4 && elapsed >= (cue_step + 1) * kTestShakeStepMs) {
                ++cue_step;
                const auto target = TestShakeTarget(cue_step);
                motion.moveRelativeFrom(scene_motion.Saved(), target.yaw, target.pitch, target.speed, cue_event);
                event_runtime.controllers.gesture.Capture(motion, now);
            }
        } else if (cue == Cue::Nod) {
            // A deeper nod than the previous -80 unit movement.
            if (cue_step == 0 && elapsed >= 650) {
                motion.moveRelativeFrom(scene_motion.Saved(), 0, 0, 270, cue_event);
                event_runtime.controllers.gesture.Capture(motion, now);
                cue_step = 1;
            }
        } else if (cue_step == 0 && elapsed >= 400) {
            cue_step = 1;
            if (cue == Cue::Happy) {
                motion.moveRelativeFrom(scene_motion.Saved(), kTestHappySecond.yaw, kTestHappySecond.pitch, kTestHappySecond.speed, cue_event);
                event_runtime.controllers.gesture.Capture(motion, now);
            }
        }
        const uint32_t finish_ms =
            cue == Cue::ShakeHead ? 2400 :
            cue == Cue::Nod ? 1350 :
            cue == Cue::Surprise ? 800 : 850;
        if (elapsed >= finish_ms &&
            (cue != Cue::ShakeHead || cue_step >= 4) &&
            (cue != Cue::Nod || cue_step >= 1)) {
            // Keep ownership until the return-to-start motion settles.
            // A bounded timeout avoids blocking all future actions if a
            // servo stops reporting movement completion.
            if ((cue == Cue::ShakeHead || cue == Cue::Nod) &&
                motion.isMoving() && elapsed < 5000) return;
            ESP_LOGI(LOG_TAG, "servo action finished: %s", cue_names[static_cast<int>(cue)]);
            cue_active = false;
            Release(sc, true);
            phase = Phase::Boot;
            if (!scene_lease.manual.Protected(now)) schedule.ResetScene();
            if (cue_event) event_runtime.manager.Complete(cue_event, now);
            cue_event = {};
        }
    }
};
Runtime r;

SceneEvent* SceneFor(Phase phase) {
    auto& c = event_runtime.controllers;
    switch (phase) {
        case Phase::NapDrowsy: case Phase::NapYawn: case Phase::NapSleep: return &c.nap;
        case Phase::NightDrowsy: case Phase::NightMessage: case Phase::NightYawn: case Phase::NightSleep: return &c.night_sleep;
        case Phase::NapWake: case Phase::NightWake: case Phase::MorningWake: return &c.wake_up;
        case Phase::Theatre: return &c.theatre;
        default: return nullptr;
    }
}
bool StopScene(void* owner, const events::Context& context, events::Result) {
    auto& sc = *static_cast<StackChan*>(owner);
    if (!scene_lease.cleaned) {
        const bool dropped = scene_lease.DropPending(context.now);
        scene_lease.TrackMotion(sc, context.now, [&] { r.ReleaseRaw(sc, true); });
        r.phase = Phase::Boot;
        if (dropped) r.schedule.ResetScene();
        scene_lease.cleaned = true;
    }
    if (!scene_lease.handoff)
        event_runtime.manager.ReleaseStoppedResources(context.token,
            SceneEvent::kFace | SceneEvent::kLight | SceneEvent::kBacklight);
    if (!scene_lease.motion.Poll(sc.motion(), context.now)) return false;
    if (scene_lease.motion.TimedOut())
        ESP_LOGW(LOG_TAG, "scene stop motion timed out; releasing ownership");
    scene_lease.token = {};
    scene_lease.motion.Reset();
    return true;
}
bool BeginManagedScene(StackChan& sc, State& next, uint32_t now) {
    auto& manager = event_runtime.manager;
    auto* target = SceneFor(next.phase);
    const bool changed = r.phase != next.phase || r.kind != next.kind;
    if (!changed && !target) return true;
    if (scene_lease.token && target && scene_lease.token.type == target->Describe().type &&
        manager.Status(scene_lease.token.type) == events::State::Running) {
        if (changed) scene_lease.TrackMotion(sc, now, [&] { r.Begin(sc, next.phase, next.kind, now, scene_lease.token); });
        return true;
    }
    if (scene_lease.token && manager.Status(scene_lease.token.type) == events::State::Running) {
        const bool leaving_wake = scene_lease.token.type == events::Id(events::EventType::WakeUp);
        auto result = leaving_wake ? voice::SceneSpeechResult() : events::Result::Completed;
        // Normal clock transitions wait for the managed greeting. If a clock
        // reset forces the scene away while speech is pending, it is canceled.
        if (result == events::Result::Running) result = events::Result::Canceled;
        if (target) {
            // A sleep-to-wake handoff retains the existing face snapshot,
            // but stops the old timed motion before transferring ownership.
            scene_lease.TrackMotion(sc, now, [&] {
                if (Runtime::SleepPreparing(r.phase) || Runtime::Sleeping(r.phase)) sc.motion().cancelTimedMove();
            });
            scene_lease.handoff = true;
            scene_lease.predecessor = result == events::Result::Completed ? scene_lease.token : events::Token{};
        } else {
            scene_lease.TrackMotion(sc, now, [&] { r.Begin(sc, next.phase, next.kind, now); });
            scene_lease.handoff = false;
        }
        scene_lease.cleaned = true;
        if (leaving_wake) wake_cleanup_active.store(true);
        manager.Complete(scene_lease.token, now, result);
    }
    if (!target) {
        if (changed && r.phase != next.phase) r.Begin(sc, next.phase, next.kind, now);
        return true;
    }
    if (scene_lease.token) return false; // stop acknowledgement is outstanding
    // The existing RGB test is suspended before a scene takes the LEDs.
    TickRgbTest(false, false);
    if (!r.own_face) sc.prepareFaceTakeover();
    tracking_controller.PauseAll(sc);
    tracking_controller.ServiceFaceEvent(sc, now);
    auto extra = SceneEvent::kLight;
    if (!r.scene_motion.Held() && (next.phase != Phase::Theatre || next.kind != Kind::Yawn))
        extra |= SceneEvent::kNeck;
    if (target == &event_runtime.controllers.night_sleep) extra |= SceneEvent::kBacklight;
    if (!manager.ResourcesAvailable(target->Describe().resources | extra)) return false;
    scene_lease.cleaned = false;
    scene_lease.handoff = false;
    scene_lease.motion.Reset();
    return target->Offer(manager, now, [&](const events::Context& context) {
        scene_lease.TrackMotion(sc, now, [&] { r.Begin(sc, next.phase, next.kind, now, context.token); });
        return events::Result::Running;
    }, &scene_lease.token, &sc, StopScene, scene_lease.predecessor, events::Dependency::AfterSuccess, nullptr, extra);
}

bool TryStartGesture(StackChan& sc, Cue cue, uint32_t now) {
    auto& manager = event_runtime.manager;
    auto& gesture = event_runtime.controllers.gesture;
    const bool face = idle.load();
    const auto resources = GestureEvent::kNeck | (face ? GestureEvent::kFace : 0);
    if (manager.Status(events::Id(events::EventType::Gesture)) != events::State::Idle) return false;
    if (face && manager.Status(events::Id(events::EventType::TouchReaction)) == events::State::Running)
        sc.prepareFaceTakeover();
    if (!manager.ResourcesAvailable(resources)) return false;
    r.Release(sc, true);
    if (face) sc.prepareFaceTakeover();
    return gesture.Offer(manager, now, [&](const events::Context& context) {
        r.BeginCue(sc, cue, now, context.token);
        return events::Result::Running;
    }, &r.cue_event, &sc,
    [](void* owner, const events::Context& context, events::Result) {
        auto& stackchan = *static_cast<StackChan*>(owner);
        if (r.cue_active) {
            r.cue_active = false;
            r.Release(stackchan, true);
            r.phase = Phase::Boot;
            if (!scene_lease.manual.Protected(context.now)) r.schedule.ResetScene();
        }
        // The controller's final target/restore may still be moving after
        // the visual sequence ends. Retain the lease until its exact command
        // settles or a newer existing hardware owner replaces it.
        event_runtime.manager.ReleaseStoppedResources(context.token, GestureEvent::kFace);
        return event_runtime.controllers.gesture.Settled(stackchan.motion(), context.now);
    }, {}, events::Dependency::AfterSuccess,
    [](void*, const events::Context&) {
        return r.cue_active ? events::Result::Running : events::Result::Canceled;
    }, face ? GestureEvent::kFace : 0);
}

ActivityPolicy::Activity CurrentResources() {
    const auto activity = voice::CurrentActivity();
    return {idle.load(), activity.AudioReserved(), activity.followup_pending,
            r.conversation.Pose() != ConversationPose::None, r.cue_active,
            IsWakeSequenceActive(), manual_sleep.Pending()};
}

struct SpeechEffectsRuntime {
    bool armed = false;
    bool active = false;
    bool has_emotion = false;
    bool owns_neck = false;
    bool neck_pending = false;
    events::Token neck_event;
    bool motion_blocked = false;
    bool at_origin = true;
    avatar::Emotion emotion = avatar::Emotion::Neutral;
    SpeechEffectPreset preset = SpeechEffectFor(avatar::Emotion::Neutral);
    uitk::Vector2i origin{0, 0};
    uint32_t motion_epoch = 0, led_epoch = 0;
    uint32_t yaw_revision = 0, pitch_revision = 0;
    uint32_t changed_at = 0;
    unsigned nod_step = 0;

    void Arm(StackChan& sc) {
        if (neck_event) StopNeck(GetHAL().millis(), events::Result::Canceled);
        *this = SpeechEffectsRuntime{};
        armed = true;
        motion_epoch = speech_motion_epoch.load();
        led_epoch = speech_led_epoch.load();
        yaw_revision = sc.motion().yawServo().getCommandRevision();
        pitch_revision = sc.motion().pitchServo().getCommandRevision();
    }

    bool TrackingHasPriority() const {
        auto& app = Application::GetInstance();
        return SpeechNeckYieldsToTracking(app.GetDeviceState(), app.IsStandaloneSpeechActive());
    }

    bool SceneAvailable() const {
        return enabled.load() && !IsSleepSceneActive() && !IsWakeSequenceActive() &&
               !r.own_face;
    }

    bool CanCommand(StackChan& sc) const {
        auto& motion = sc.motion();
        return !motion_blocked && speech_motion_epoch.load() == motion_epoch && !r.cue_active &&
            queued_cue.load() < 0 && SceneAvailable() && !r.scene_motion.Owned() &&
            !motion.isModifyLocked() && !sc.avatar().isModifyLocked() &&
            (!owns_neck || (yaw_revision == motion.yawServo().getCommandRevision() &&
                            pitch_revision == motion.pitchServo().getCommandRevision()));
    }
    void IssueTarget(StackChan& sc, int yaw, int pitch, int speed, uint32_t now) {
        auto& motion = sc.motion();
        motion.moveRelativeFrom(origin, yaw, pitch, speed, neck_event);
        yaw_revision = motion.yawServo().getCommandRevision();
        pitch_revision = motion.pitchServo().getCommandRevision();
        at_origin = yaw == 0 && pitch == 0;
        event_runtime.controllers.gesture.Capture(motion, now);
    }
    bool FinishPhysical(const events::Context& context) {
        // This callback can outlive the audio event. Restore only the exact
        // command still owned by this speech, then wait for both axes.
        auto& sc = GetStackChan();
        if (neck_event == context.token) {
            if (owns_neck && !at_origin && !TrackingHasPriority() && CanCommand(sc))
                IssueTarget(sc, 0, 0, 200, context.now);
            neck_event = {};
            owns_neck = neck_pending = false;
            tracking_controller.SetSpeechPaused(false);
        }
        return event_runtime.controllers.gesture.Settled(sc.motion(), context.now);
    }
    void StopNeck(uint32_t now, events::Result result = events::Result::Completed) {
        if (neck_event) event_runtime.manager.Complete(neck_event, now, result);
        neck_event = {};
        owns_neck = neck_pending = false;
        tracking_controller.SetSpeechPaused(false);
    }
    bool MotionAvailable(StackChan& sc) {
        if (!CanCommand(sc) || (neck_event && !event_runtime.manager.IsRunning(neck_event))) {
            // A newer owner must never be undone by a delayed speech restore.
            motion_blocked = true;
            StopNeck(GetHAL().millis(), events::Result::Canceled);
        }
        return !motion_blocked;
    }
    bool StartNeck(StackChan& sc, uint32_t now) {
        if (TrackingHasPriority() || !MotionAvailable(sc)) return false;
        auto& manager = event_runtime.manager;
        auto& gesture = event_runtime.controllers.gesture;
        if (!manager.ResourcesAvailable(GestureEvent::kNeck)) return false;
        const auto speech = Application::GetInstance().CurrentSpeechActivity();
        events::Token parent{speech.type, speech.generation};
        if (!parent) parent = manager.External().Current(events::Id(events::EventType::Conversation));
        if (parent && !manager.IsRunning(parent)) return false;
        return gesture.Offer(manager, now, [&](const events::Context& context) {
            tracking_controller.SetSpeechPaused(true);
            tracking_controller.Invalidate();
            origin = sc.motion().getCurrentAngles();
            neck_event = context.token;
            owns_neck = true;
            neck_pending = false;
            IssueTarget(sc, preset.yaw, preset.pitch, preset.speed, now);
            return events::Result::Running;
        }, &neck_event, this,
        [](void* owner, const events::Context& context, events::Result) {
            return static_cast<SpeechEffectsRuntime*>(owner)->FinishPhysical(context);
        }, parent, parent ? events::Dependency::Concurrent : events::Dependency::AfterSuccess);
    }
    void Target(StackChan& sc, int yaw, int pitch, int speed) {
        if (!neck_event || !MotionAvailable(sc)) return;
        if (TrackingHasPriority()) {
            StopNeck(GetHAL().millis(), events::Result::Canceled);
            return;
        }
        IssueTarget(sc, yaw, pitch, speed, GetHAL().millis());
    }

    void Set(StackChan& sc, avatar::Emotion next, uint32_t now) {
        if (!active || (has_emotion && emotion == next)) return;
        has_emotion = true;
        emotion = next;
        preset = SpeechEffectFor(next);
        changed_at = now;
        nod_step = 0;
        if (speech_led_epoch.load() == led_epoch && SceneAvailable()) {
            if (next == avatar::Emotion::Happy || next == avatar::Emotion::Fun)
                SetConversationRandomLighting();
            else
                SetConversationLighting(preset.red, preset.green, preset.blue);
        }
        if (TrackingHasPriority()) {
            // Conversation emotions still update the LED and face, but do
            // not reserve the neck or retry a suppressed gesture.
            if (neck_event || owns_neck || neck_pending)
                StopNeck(now, events::Result::Canceled);
        } else if (MotionAvailable(sc)) {
            if (preset.speed == 0) {
                if (owns_neck && !at_origin) Target(sc, 0, 0, 200);
                neck_pending = false;
            } else if (owns_neck) {
                Target(sc, preset.yaw, preset.pitch, preset.speed);
            } else {
                // A tracking stop ACK can still be outstanding. Retry only
                // within this emotion's original gesture time window.
                neck_pending = !StartNeck(sc, now) && !motion_blocked;
            }
        }
        ESP_LOGI(LOG_TAG, "[EMOTION_EFFECT] emotion=%d rgb=%u,%u,%u neck=%d",
                 static_cast<int>(next), static_cast<unsigned>(preset.red),
                 static_cast<unsigned>(preset.green), static_cast<unsigned>(preset.blue),
                 owns_neck && !motion_blocked);
    }

    void Tick(StackChan& sc, uint32_t now) {
        if (!active || (!owns_neck && !neck_pending)) return;
        // A standalone gesture may be interrupted by a conversation. Yield
        // without issuing a competing return-to-origin command or retry.
        if (TrackingHasPriority()) {
            StopNeck(now, events::Result::Canceled);
            return;
        }
        if (!MotionAvailable(sc)) return;
        const auto elapsed = now - changed_at;
        // Release the tracking hold as soon as the finite gesture is done.
        const uint32_t finish_ms = preset.shake ? 2400 : preset.happy_sway ? 1250 :
            preset.nods ? preset.nods * 2 * preset.step_ms + 400 : 1200;
        if (elapsed >= finish_ms) {
            StopNeck(now);
            ESP_LOGI(LOG_TAG, "[EMOTION_EFFECT] gesture complete; awaiting exact stop");
            return;
        }
        if (neck_pending && !StartNeck(sc, now)) return;
        if (!owns_neck) return;
        if (preset.shake) {
            if (nod_step < 4 && elapsed >= (nod_step + 1) * kTestShakeStepMs) {
                ++nod_step;
                const auto target = TestShakeTarget(nod_step);
                Target(sc, target.yaw, target.pitch, target.speed);
            }
            return;
        }
        if (preset.happy_sway) {
            const auto elapsed = now - changed_at;
            if (nod_step < 2 && elapsed >= 850) {
                nod_step = 2;
                Target(sc, 0, 0, 200);
            } else if (nod_step == 0 && elapsed >= preset.step_ms) {
                nod_step = 1;
                Target(sc, kTestHappySecond.yaw, kTestHappySecond.pitch, kTestHappySecond.speed);
            }
            return;
        }
        if (!preset.nods) return;
        const auto step = SpeechNodStep(preset.nods, now - changed_at, preset.step_ms);
        if (step == nod_step) return;
        nod_step = step;
        const bool home = SpeechNodAtOrigin(step);
        Target(sc, home ? 0 : preset.yaw, home ? 0 : preset.pitch, preset.speed);
    }

    void End(StackChan& sc) {
        if (active) {
            StopNeck(GetHAL().millis());
            if (speech_led_epoch.load() == led_epoch)
                ReleaseConversationLighting();
        }
        tracking_controller.SetSpeechPaused(false);
        tracking_controller.Invalidate();
        *this = SpeechEffectsRuntime{};
    }
};
SpeechEffectsRuntime speech_effects;

void DreamRemarkTick(StackChan& sc, const State& state, uint32_t now, bool interrupted_by_user) {
    if (!voice::FollowupActive()) {
        dream_remark_motif = avatar_dream::Motif::None;
        // A cancel requested outside a followup must not leak into the next
        // dream remark episode.
        dream_remark_cancel_requested.store(false);
        if (state.phase != Phase::NapSleep) completed_dream.Clear();
        return;
    }
    auto& app = Application::GetInstance();
    const bool greeting = app.IsStandaloneSpeechActive();
    const bool allowed_phase = state.phase == Phase::NapWake || state.phase == Phase::Awake;
    const bool in_conversation = !idle.load() && !greeting && app.GetDeviceState() != kDeviceStateIdle;
    const bool allowed = allowed_phase && !interrupted_by_user && !in_conversation &&
        !r.cue_active && r.conversation.Pose() == ConversationPose::None &&
        !manual_sleep.Pending() && !quiet_mode::Active() &&
        !dream_remark_cancel_requested.exchange(false);
    const bool ready = voice::TickFollowup(now, allowed, state.phase == Phase::NapWake,
                                          SubtitleController::PresentationPending() || IsWakeSequenceActive());
    if (!voice::FollowupActive()) {
        dream_remark_motif = avatar_dream::Motif::None;
        completed_dream.Clear();
        dream_remark_cancel_requested.store(false);
        return;
    }
    if (!ready) return;
    const char* words = completed_dream.Dream() == dream_remark_motif ? completed_dream.Payload() : nullptr;
    const auto* cfg = voice::Current();
    if (!words || !cfg) {
        CancelDreamRemark("missing_payload");
        return;
    }
    if (voice::RequestFollowup(*cfg, words)) {
        ESP_LOGI(LOG_TAG, "[SPEECH] kind=dream_remark phase=requested motif=%s",
                 avatar_dream::Name(dream_remark_motif));
        dream_remark_motif = avatar_dream::Motif::None;
        completed_dream.Clear(); // RequestAnnouncement has copied the context.
        dream_remark_cancel_requested.store(false);
    }
}
}

ControllerEventManager& ManagedEvents() { return event_runtime.manager; }
ControllerEvents& ManagedControllers() { return event_runtime.controllers; }

// Existing sleep/wake and explicit gestures may still own the face/LEDs.
// Their original presentation callbacks are delegates of that owner, not
// competing claims. Only the normal display path needs a separate lease.
bool ScenePresentationOwns(events::ResourceMask mask) {
    auto owns = [&](events::Token token) {
        return token && (event_runtime.manager.Resources().Held(token) & mask) == mask;
    };
    return r.own_face && (owns(scene_lease.token) || (r.cue_active && owns(r.cue_event)));
}
bool AcquireDisplayFace(FaceLeaseOwner who) {
    return ScenePresentationOwns(SceneEvent::kFace) ||
           display_face.Acquire(event_runtime.manager, who);
}
bool DisplayFaceOwned() { return display_face.Held(); }
bool DisplayFaceHeldBy(FaceLeaseOwner who) { return display_face.HeldBy(who); }
void ReleaseDisplayFace(FaceLeaseOwner who) { display_face.Release(who); }
void ReleaseAllDisplayFace() { display_face.ReleaseAll(); }
MouthSurface CurrentMouthSurface(bool pcm_fresh, bool pcm_was_fresh, bool modify_locked) {
    MouthContext ctx;
    ctx.modify_locked = modify_locked;
    ctx.rest_overlay = r.own_face && (Runtime::Sleeping(r.phase) ||
        r.phase == Phase::NapWake || r.phase == Phase::NightWake ||
        r.phase == Phase::NapYawn || r.phase == Phase::NightYawn ||
        (r.phase == Phase::Theatre && r.kind == Kind::Yawn) ||
        (r.cue_active && r.cue == Cue::Surprise));
    ctx.thinking = r.conversation.Pose() == ConversationPose::Thinking;
    ctx.pcm_fresh = pcm_fresh;
    ctx.pcm_was_fresh = pcm_was_fresh;
    return DecideMouthSurface(ctx);
}


// Audio-owner bridge: only the shared metadata ledger is accessed here.
// No LVGL/servo work, no wait on the Stage1 update task.
static_assert(static_cast<uint16_t>(AudioActivityType::Conversation) == events::Id(events::EventType::Conversation));
static_assert(static_cast<uint16_t>(AudioActivityType::WakeReply) == events::Id(events::EventType::WakeReply));
static_assert(static_cast<uint16_t>(AudioActivityType::Notification) == events::Id(events::EventType::Notification));
static_assert(static_cast<uint16_t>(AudioActivityType::WakeReplyPreparation) == events::Id(events::EventType::WakeReplyPreparation));
static_assert(static_cast<uint16_t>(AudioActivityType::Greeting) == events::Id(events::EventType::Greeting));
static_assert(static_cast<uint16_t>(AudioActivityType::LowBattery) == events::Id(events::EventType::LowBattery));
static_assert(kActivityAudioOutput == events::Mask(events::Resource::AudioOutput));
static_assert(kActivityAudioInput == events::Mask(events::Resource::AudioInput));
static_assert(kActivityLiveSession == events::Mask(events::Resource::LiveSession));
static_assert(static_cast<uint8_t>(AudioActivityResult::Completed) == static_cast<uint8_t>(events::Result::Completed));
static_assert(static_cast<uint8_t>(AudioActivityResult::Skipped) == static_cast<uint8_t>(events::Result::Skipped));
extern "C" uint32_t stackchan_audio_event_begin(uint16_t type, uint32_t parent, uint32_t mask) {
    return ManagedEvents().External().Begin(type, GetHAL().millis(), mask,
        parent ? events::Token{events::Id(events::EventType::Conversation), parent} : events::Token{}).generation;
}
extern "C" bool stackchan_audio_event_acquire(uint16_t type, uint32_t generation, uint32_t mask) {
    return ManagedEvents().External().Acquire({type,generation},mask);
}
extern "C" bool stackchan_audio_event_holds(uint16_t type, uint32_t generation, uint32_t mask) {
    return (ManagedEvents().Resources().Held({type,generation}) & mask) == mask;
}
extern "C" void stackchan_audio_event_finish(uint16_t type, uint32_t generation, bool external, uint8_t result) {
    if (external) ManagedEvents().External().Finish({type,generation}, GetHAL().millis(), static_cast<events::Result>(result));
    else ManagedEvents().ReleaseCompletedExternalResources({type,generation}, SpeechEventBase::kResources);
}


void Start() {
    if (!event_runtime.Initialize()) {
        ESP_LOGE(LOG_TAG, "event registration failed");
        return;
    }
    tracking_controller.Invalidate();
    // Start after the StackChanAvatarDisplay has attached its avatar.
    quiet_mode::Init();
    voice::Init();
    Application::GetInstance().ConfigureWakeReply(voice::Current() ? voice::Current()->wake_reply : "");
    environment::Init();
    voice::Reset();
    CancelDreamRemark();
    r = Runtime{};
    speech_effects = SpeechEffectsRuntime{};
    tracking_controller.Reset();
    const Config config = SettingsManager::Load();
    registered_wake_minute.store(config.wake_minute, std::memory_order_release);
    if (!r.schedule.SetConfig(config)) {
        ESP_LOGE(LOG_TAG, "stage-1 config rejected; using defaults");
    }
    ESP_LOGI(LOG_TAG, "config wake=%u sleep=%u theatre=%d naps=%d chance=%u",
             config.wake_minute, config.sleep_minute, config.theatre,
             config.naps, config.nap_chance);
    idle.store(false); interrupted.store(false);
    wake_intents.store(0); sleep_wake_eligible.store(false);
    wake_sequence_active.store(false);
    wake_cleanup_active.store(false);
    manual_motion.store(false); manual_led.store(false);
    queued_cue.store(-1); owns_auto.store(false);
    event_runtime.Reset(GetHAL().millis());
    // Re-enable stage-1 runtime for the controlled audio/WebSocket A/B test.
    // Keep the scene redraw rate limit in place.
    wake_reply_prepare_allowed.store(false);
    wake_reply_play_allowed.store(false);
    enabled.store(true);
    // Called from the Xiaozhi main event task before regular wake-word audio.
    // One atomic wake intent drives the existing avatar action; the callback
    // returns only the configured utterance, not an HTTP endpoint.
    Application::GetInstance().SetWakeWordAnnouncementProvider([]() -> std::string {
        if (!enabled.load() || !sleep_wake_eligible.load() ||
            wake_sequence_active.load() || wake_intents.load() != 0) return {};
        // Web settings are saved under LVGL's lock. Snapshot the phrase
        // under that same lock so a concurrent edit cannot tear a UTF-8
        // utterance; the microphone/network code runs after unlocking.
        if (!lvgl_port_lock(100)) return {};
        const auto* settings = voice::Current();
        const std::string greeting = settings ? settings->wake_word : "";
        lvgl_port_unlock();
        if (greeting.empty() || !RequestWakeWord()) return {};
        return greeting;
    });
    status_logged = false;
    last_status_log_at = 0;
    ESP_LOGI(LOG_TAG, "runtime started enabled=true");
}
void Stop() {
    if (DetectionTestBusy()) {
        StopDetectionTest(DetectionTestOwner());
        tracking_controller.StopCorrections(GetStackChan());
    }
    GetHAL().cancelRandomRgb();
    enabled.store(false);
    tracking_controller.Invalidate();
    environment::SetIdle(false);
    Application::GetInstance().SetWakeWordAnnouncementProvider({});
    Application::GetInstance().ConfigureWakeReply("");
    wake_reply_prepare_allowed.store(false);
    wake_reply_play_allowed.store(false);
    voice::Cancel();
    voice::Reset();
    voice::Stop();
    CancelDreamRemark();
    r.RestoreNightBacklight();
    r.Release(GetStackChan(), true);
    scene_lease.ClearPending(); // teardown overrides manual protection
    r.FinishInterruptedCue(GetHAL().millis());
    ReleaseAllDisplayFace();
    ReleaseConversationLighting();
    r.ClearVisuals();
    event_runtime.Reset(GetHAL().millis());
    r = Runtime{};
    speech_effects = SpeechEffectsRuntime{};
    tracking_controller.Reset();
    queued_cue.store(-1);
    owns_auto.store(false);
    wake_intents.store(0); sleep_wake_eligible.store(false);
    wake_sequence_active.store(false);
    wake_cleanup_active.store(false);
    pending_voice_test.Clear();
}
// Caller holds the same LVGL lock used by Update(), so scene state is serialized.
Config GetConfig() { return r.schedule.GetConfig(); }
bool SetConfig(const Config& config) {
    if (!SettingsManager::Apply(r.schedule, config)) return false;
    registered_wake_minute.store(config.wake_minute, std::memory_order_release);
    // Saving settings is not user activity; keep the current scene intact.
    ESP_LOGI(LOG_TAG, "stage-1 config saved and applied");
    return true;
}
void OnStandby(bool ready) {
    idle.store(ready);
    if (!ready && !wake_sequence_active.load()) voice::Cancel();
    if (!ready) {
        if (owns_auto.load()) ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] interrupt source=standby_off");
        interrupted.store(true);
    }
}
void NotifyExternalSpeech() {
    // Xiaozhi owns the speech bubble once any ASR/system/TTS text arrives.
    // The end of a wake animation must never delete a newer subtitle.
    r.own_speech = 0;
}
bool RequestWakeTouch(const char* source) {
    if (low_battery::Active() || DetectionTestBusy()) return true;
    if (!enabled.load()) return false;
    if (wake_sequence_active.load()) {
        dream_remark_cancel_requested.store(true);
        return true; // consume repeated contact
    }
    if (!sleep_wake_eligible.load()) return false;
    ESP_LOGI(LOG_TAG, "[SLEEP_DIAG] wake_request source=%s kind=touch", source ? source : "unknown");
    wake_intents.fetch_or(1);
    return true;
}
bool RequestWakeWord() {
    if (low_battery::Active() || DetectionTestBusy()) return true;
    if (!enabled.load()) return false;
    if (wake_sequence_active.load()) {
        dream_remark_cancel_requested.store(true);
        return true;
    }
    if (!sleep_wake_eligible.load()) return false;
    wake_intents.fetch_or(2);
    return true;
}
bool RequestVoiceTest(const char* kind, const char* text) {
    if (!kind || !text || pending_voice_test.Active()) return false;
    if (std::strcmp(kind, "monologue") != 0 && std::strcmp(kind, "test") != 0) return false;
    const auto* config = voice::Current();
    if (!config) return false;
    if (!IsSleepSceneActive()) return voice::Request(*config, kind, text, true);
    // Sleep preparation (drowsy/message) cannot take a wake intent yet;
    // report busy instead of speaking over the sleep face.
    if (!sleep_wake_eligible.load()) return false;
    if (!pending_voice_test.Queue(kind, text, GetHAL().millis())) return false;
    // Manual wake: GreetingFor(Manual) is None, so no caption bubble
    // without audio; the queued test speech itself follows the wake.
    wake_intents.fetch_or(4);
    ESP_LOGI(LOG_TAG, "[SPEECH] kind=%s phase=queued_after_wake", kind);
    return true;
}
extern "C" bool stackchan_wake_reply_prepare_allowed() {
    return enabled.load() && idle.load() && wake_reply_prepare_allowed.load() &&
        !quiet_mode::Active() && !low_battery::Active() &&
        !IsWakeSequenceActive();
}
extern "C" bool stackchan_wake_reply_manual_prepare_allowed() {
    // Explicit web saves do not emit sound: allow quiet and theatre modes.
    // Keep the existing sleep/wake and low-battery exclusion.
    return enabled.load() && idle.load() && wake_reply_play_allowed.load() &&
        !low_battery::Active() && !sleep_wake_eligible.load() &&
        !IsWakeSequenceActive();
}
extern "C" bool stackchan_wake_reply_play_allowed() {
    return enabled.load() && wake_reply_play_allowed.load() && !low_battery::Active() &&
        !sleep_wake_eligible.load() && !IsWakeSequenceActive();
}
bool IsWakeSequenceActive() {
    return wake_sequence_active.load() || wake_cleanup_active.load() || wake_intents.load() != 0;
}
bool IsSleepWakeEligible() {
    return sleep_wake_eligible.load();
}
bool IsNapSleepActive() {
    return enabled.load() && r.phase == Phase::NapSleep;
}
bool IsNightBedtimeMessageActive() {
    return enabled.load() && r.phase == Phase::NightMessage;
}
bool IsSleepSceneActive() {
    return enabled.load() && (Runtime::SleepPreparing(r.phase) || Runtime::Sleeping(r.phase));
}
void CancelForExternalChange(StackChan& sc, const char* source) {
    if (!enabled.load()) return;
    if (IsSleepSceneActive() || r.phase == Phase::NightTemporary || r.phase == Phase::NightPending)
        ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] reset source=external:%s phase=%d standby=%d",
                 source ? source : "unknown", static_cast<int>(r.phase), idle.load());
    r.EndConversation(sc);
    CancelDreamRemark();
    r.RestoreNightBacklight();
    r.Release(sc, true);
    r.FinishInterruptedCue(GetHAL().millis());
    queued_cue.store(-1); // New explicit motion must not be followed by a stale gesture.
    r.phase = Phase::Boot;
    // Trailing callbacks of the finished conversation must not drop a
    // deferred manual sleep; it retries once resources drain.
    if (!scene_lease.manual.Protected(GetHAL().millis())) r.schedule.ResetScene();
    interrupted.store(true); // Reset the idle scene even if the caller is a touch event.
}
void NotifyManualMotion() {
    tracking_controller.Invalidate();
    speech_motion_epoch.fetch_add(1);
    if (owns_auto.load()) ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] interrupt source=manual_motion");
    manual_motion.store(true); dream_remark_cancel_requested.store(true); interrupted.store(true);
}
void NotifyManualLed() {
    GetHAL().cancelRandomRgb();
    ReleaseConversationLighting();
    speech_led_epoch.fetch_add(1);
    if (owns_auto.load()) ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] interrupt source=manual_led");
    manual_led.store(true); dream_remark_cancel_requested.store(true); interrupted.store(true);
}
void PrepareSpeechExpression(StackChan& sc, const char* source) {
    // An explicit voice gesture may arrive before the first TTS status or
    // another emotion. Keep it queued/active while releasing the old face.
    if (r.cue_active || queued_cue.load() >= 0) {
        r.EndConversation(sc);
        return;
    }
    CancelForExternalChange(sc, source);
}
void BeginSpeechTurn(StackChan& sc) {
    speech_effects.Arm(sc);
}
void StartSpeechEffects(StackChan& sc, avatar::Emotion emotion) {
    if (speech_effects.active) return;
    auto& app = Application::GetInstance();
    if (!ConversationPerceptionAllowed(app.GetDeviceState(), app.IsStandaloneSpeechActive()))
        tracking_controller.PauseAll(sc);
    if (!speech_effects.armed) speech_effects.Arm(sc);
    speech_effects.active = true;
    speech_effects.Set(sc, emotion, GetHAL().millis());
}
void UpdateSpeechEffects(StackChan& sc, avatar::Emotion emotion) {
    speech_effects.Set(sc, emotion, GetHAL().millis());
}
void EndSpeechEffects(StackChan& sc) { speech_effects.End(sc); }

void SetConversationPose(StackChan& sc, ConversationPose pose) {
    if (!enabled.load() || !sc.hasAvatar()) return;
    CancelDreamRemark();
    r.BeginConversation(sc, pose, GetHAL().millis());
}
void BeginListeningComplete(StackChan& sc) {
    if (!enabled.load() || !sc.hasAvatar()) return;
    if (r.conversation.Pose() != ConversationPose::Listening) return;
    r.BeginConversation(sc, ConversationPose::Thinking, GetHAL().millis());
    ESP_LOGI(LOG_TAG, "S3 face: listening nod -> thinking");
}
bool IsConversationFaceActive() {
    return r.conversation.Pose() != ConversationPose::None;
}
bool IsAutonomousSceneActive() { return owns_auto.load() || wake_cleanup_active.load() || DetectionTestBusy(); }
bool CanRunRgbTest() {
    auto& app = Application::GetInstance();
    return !low_battery::Active() && app.GetDeviceState() == kDeviceStateIdle &&
           !app.IsAnnouncementActive() && !voice::IsBusy() &&
           !IsAutonomousSceneActive() && !IsSleepSceneActive() &&
           !IsWakeSequenceActive() && queued_cue.load() < 0 && !scene_lease.pending_active.load() && GetStackChan().hasAvatar();
}
bool IsIdleServoMotionBlocked() {
    if (low_battery::Active()) return true;
    // Suppress ordinary random head movement for the entire scene and
    // at least 3000ms from theatre start, even for 2.8s skits.
    const uint32_t until = r.theatre_motion_protect_until;
    return ActivityPolicy::IdleMotionBlocked(false, tracking_controller.Active(), tracking_controller.Stopping(),
        tracking_controller.PitchRequested(), tracking_controller.Pending(), IsAutonomousSceneActive(),
        voice::CurrentActivity().BlocksIndependent() || queued_cue.load() >= 0 || scene_lease.pending_active.load(), until, GetHAL().millis());
}
bool RequestSleep() {
    if (low_battery::Active() || DetectionTestBusy()) return false;
    if (!enabled.load()) return false;
    manual_sleep.Publish(GetHAL().millis());
    ESP_LOGI(LOG_TAG, "manual sleep queued until conversation playback completes");
    return true;
}
bool RequestCue(const char* id) {
    if (low_battery::Active()) return false;
    if (!id || !enabled.load() || IsAutonomousSceneActive()) return false;
    for (int i = 0; i < static_cast<int>(Cue::Count); ++i) {
        if (std::strcmp(id, cue_names[i]) != 0) continue;
        int empty = -1;
        // Refuse overlapping requests rather than replacing a queued action.
        if (!queued_cue.compare_exchange_strong(empty, i)) return false;
        tracking_controller.Invalidate();
        speech_motion_epoch.fetch_add(1);
        return true;
    }
    return false;
}

bool IsSpeechTrackingPaused() { return low_battery::Active() || tracking_controller.SpeechPaused(); }
void RequestWakeSearchPitch() {
    if (low_battery::Active() || DetectionTestBusy()) return;
    tracking_controller.RequestWakePitch();
}
void StartPersonSearch(int yaw_delta) {
    if (low_battery::Active() || DetectionTestBusy()) return;
    tracking_controller.StartPerson(EncodeInitialSearch(yaw_delta));
}
void ResumePersonSearch(SearchSide side) {
    if (low_battery::Active() || DetectionTestBusy()) return;
    tracking_controller.StartPerson(EncodeResumeSearch(side));
}
void StartFacePitchSearch() {
    if (low_battery::Active() || DetectionTestBusy()) return;
    tracking_controller.StartPitch();
}
void StopFacePitchSearch() { tracking_controller.StopPitch(); }
bool IsFacePitchSearchRequested() { return tracking_controller.PitchRequested(); }
void StopPersonSearch() {
    tracking_controller.StopPerson();
}
bool IsPersonSearchActive() { return tracking_controller.Active(); }
bool IsPersonSearchStopping() { return tracking_controller.Stopping(); }


uint32_t PerceptionGeneration() { return tracking_controller.Generation(); }
void InvalidatePerception() { tracking_controller.Invalidate(); }
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking) {
    const auto generation = PerceptionGeneration();
    return RequestPerceptionLook(yaw_delta, pitch_delta, face_tracking, GetHAL().millis(), generation);
}
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking,
                           uint32_t captured, uint32_t generation) {
    return RequestPerceptionLook(yaw_delta, pitch_delta, face_tracking, captured, generation, kPerceptionMaxAgeMs);
}
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking,
                           uint32_t captured, uint32_t generation, uint32_t max_age_ms, int64_t pose_us) {
    if (low_battery::Active() || !enabled.load() ||
        detection_test_state.load() == DetectionTestState::Stopping) return false;
    return tracking_controller.Publish(yaw_delta, pitch_delta, face_tracking, captured, generation, max_age_ms, pose_us);
}

// The board latches three fresh low-battery samples. All scene work stays
// under the existing LVGL update lock; the PMIC timer performs only the final
// storage-serialized, freshly verified power-off command.
class PowerController {
public:
    bool Tick(StackChan& sc, uint32_t now);
private:
    bool entered = false, motion_done = false, torque_released = false, app_mode_set = false;
    uint32_t entered_at = 0, scene_epoch = 0, last_motion_check = 0;
    stackchan::low_battery::Sequence sequence;
    events::Token power_event_;
};
static PowerController power_manager;
bool PowerController::Tick(StackChan& sc, uint32_t now) {
    namespace low = stackchan::low_battery;
    auto& app = Application::GetInstance();
    const uint32_t current_epoch = low::Epoch();
    if (!(current_epoch & 1U) || (entered && scene_epoch != current_epoch)) {
        if (!entered) return false;
        if (!app.SetLowBatteryMode(false)) return true;
        sc.motion().cancelTimedMove();
        sc.motion().setTorqueEnabled(false);
        sc.avatar().setModifyLock(false);
        sc.avatar().setEmotion(avatar::Emotion::Neutral);
        sc.avatar().clearSpeech();
        sc.avatar().mouth().setWeight(0);
        if (power_event_) event_runtime.manager.Complete(power_event_, now, events::Result::Canceled);
        power_event_ = {};
        tracking_controller.RestoreExternalPower();
        idle.store(app.GetDeviceState() == kDeviceStateIdle);
        interrupted.store(true);
        entered = false;
        ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=restored_external_power");
        return low::Active();
    }
    if (!entered) {
        entered = true;
        entered_at = now;
        scene_epoch = current_epoch;
        last_motion_check = now - 200;
        motion_done = torque_released = app_mode_set = false;
        sequence.Begin(now);
        sc.prepareFaceTakeover();
        // Do not let an old sleep or speech gesture restore its previous neck
        // pose just before the slow return to the calibrated home.
        r.scene_motion.SetRestore(false);
        speech_effects.owns_neck = false;
        speech_effects.End(sc);
        CancelForExternalChange(sc, "low_battery");
        scene_lease.ClearPending(); // shutdown overrides manual protection
        ReleaseAllDisplayFace();
        ReleaseConversationLighting();
        StopPersonSearch();
        tracking_controller.PausePitchAndCorrections(sc);
        tracking_controller.SetSpeechPaused(true);
        wake_intents.store(0);
        sleep_wake_eligible.store(false);
        event_runtime.Reset(GetHAL().millis());
        voice::Quiet();
        voice::Reset();
        environment::SetIdle(false);
        auto enter_face = [&] {
            sc.avatar().setModifyLock(true);
            sc.avatar().setEmotion(avatar::Emotion::LowBattery);
            sc.avatar().setSpeech(low::kPhrase);
        };
        if (!event_runtime.controllers.low_battery.Offer(event_runtime.manager, now,
            [&](const events::Context&) { enter_face(); return events::Result::Running; }, &power_event_))
            enter_face(); // Never delay the existing power protection path.
        if (power_event_) event_runtime.manager.AcquireOptional(power_event_, SceneEvent::kFace);
        ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=scene_started");
    }
    if (!app_mode_set) app_mode_set = app.SetLowBatteryMode(true);
    if (!motion_done && now - last_motion_check >= 200) {
        last_motion_check = now;
        // A native sweep must be stopped before issuing another target.
        // Never initiate the farewell move from interpolated fallback data.
        int yaw = 0, pitch = 0;
        if (tracking_controller.EndPerson(sc, true) &&
            sc.motion().yawServo().tryGetCurrentAngle(yaw) &&
            sc.motion().pitchServo().tryGetCurrentAngle(pitch)) {
            if (power_event_) event_runtime.manager.AcquireOptional(power_event_, SceneEvent::kNeck);
            sc.motion().yawServo().trackWithSpeed(0, 100, &yaw, power_event_);
            sc.motion().pitchServo().trackWithSpeed(0, 100, &pitch, power_event_);
            motion_done = true;
            ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=slow_home yaw=%d pitch=%d rate=100", yaw, pitch);
        } else if (now - entered_at >= 3000) {
            // Physical feedback is unavailable. Skip motion rather than
            // guessing the pose or holding up the battery protection.
            sc.motion().setTorqueEnabled(false);
            motion_done = true;
            ESP_LOGW(LOG_TAG, "[LOW_BATTERY] phase=home_skipped_no_feedback");
        }
    }
    if (sc.avatar().getEmotion() != avatar::Emotion::LowBattery)
        sc.avatar().setEmotion(avatar::Emotion::LowBattery);
    // Only the existing PCM observer controls mouth opening; no extra timer.
    sc.avatar().mouth().setWeight(app.GetDeviceState() == kDeviceStateSpeaking
        ? speech_mouth::Opening(now) : 0);
    if (sequence.phase == low::Phase::Admission && app_mode_set &&
        now - sequence.since < low::kAdmissionTimeoutMs &&
        app.RequestAnnouncement("low_battery", low::kPhrase, true)) {
        sequence.Queued(now);
        ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=announcement_requested");
    }
    const auto before = sequence.phase;
    const bool due = sequence.Tick(now, app.IsAnnouncementActive(),
                                   app.GetAudioService().IsPlaybackIdle());
    if (sequence.phase == low::Phase::Grace && before != low::Phase::Grace)
        ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=grace_started duration_ms=30000 source=%s",
                 before == low::Phase::Speech ? "announcement_ended_or_timeout" : "announcement_unavailable");
    if (due && !torque_released) {
        sc.motion().cancelTimedMove();
        sc.motion().setTorqueEnabled(false);
        torque_released = true;
        low::MarkReady(scene_epoch);
        if (power_event_) event_runtime.manager.Complete(power_event_, now);
        power_event_ = {};
        ESP_LOGI(LOG_TAG, "[LOW_BATTERY] phase=ready_for_power_off");
    }
    return true;
}

static void LogNapSchedule(Clock& clock) {
    const auto notice = clock.TakeNapNotice();
    if (notice.reset != NapReset::None) {
        const char* reason = notice.reset == NapReset::Config ? "config" :
            notice.reset == NapReset::Night ? "night" :
            notice.reset == NapReset::ClockInvalid ? "clock_invalid" :
            notice.reset == NapReset::ManualNap ? "manual_nap" : "full";
        ESP_LOGI(LOG_TAG, "[NAP] phase=reset reason=%s", reason);
    }
    if (notice.scheduled_ms)
        ESP_LOGI(LOG_TAG, "[NAP] phase=scheduled delay_ms=%lu",
                 static_cast<unsigned long>(notice.scheduled_ms));
    if (notice.deferred)
        ESP_LOGI(LOG_TAG, "[NAP] phase=deferred");
}
static void LogNapProgress(const State& state, unsigned chance, events::Token token) {
    static Phase previous = Phase::Awake;
    static events::Token nap_token;
    if (token.type == events::Id(events::EventType::Nap)) nap_token = token;
    const auto id = static_cast<unsigned>(nap_token.generation);
    if (state.nap_draw != NapDraw::None) {
        if (state.nap_draw == NapDraw::Won)
            ESP_LOGI(LOG_TAG, "[NAP] phase=draw_won managed_id=%u chance=%u", id, chance);
        else
            ESP_LOGI(LOG_TAG, "[NAP] phase=draw_missed chance=%u", chance);
    }
    if (state.phase == previous) return;
    switch (state.phase) {
        case Phase::NapDrowsy:
            if (state.nap_draw == NapDraw::None)
                ESP_LOGI(LOG_TAG, "[NAP] phase=preparing managed_id=%u", id);
            break;
        case Phase::NapYawn:
            break;
        case Phase::NapSleep:
            ESP_LOGI(LOG_TAG, "[NAP] phase=asleep managed_id=%u", id);
            break;
        case Phase::NapWake: {
            const char* cause = state.wake_reason == WakeReason::Timer ? "timer" :
                state.wake_reason == WakeReason::Word ? "wake_word" :
                state.wake_reason == WakeReason::Manual ? "manual" : "touch";
            ESP_LOGI(LOG_TAG, "[NAP] phase=woke managed_id=%u cause=%s", id, cause);
            nap_token = {};
            break;
        }
        default:
            if (previous == Phase::NapDrowsy || previous == Phase::NapYawn ||
                previous == Phase::NapSleep)
                ESP_LOGI(LOG_TAG, "[NAP] phase=canceled managed_id=%u", id);
            nap_token = {};
            break;
    }
    previous = state.phase;
}

bool DetectionTestActive() { return detection_test_state.load()==DetectionTestState::Running; }
bool DetectionTestBusy() { return detection_test_state.load()!=DetectionTestState::Idle; }
// CoreP4X excludes stackchan_perception.cc (no built-in camera yet);
// detection-test calls must still link with perception disabled.
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
static bool PerceptionStartTest() { return StackChanPerception::StartTest(); }
static void PerceptionStopTest() { StackChanPerception::StopTest(); }
static bool PerceptionTestWorkerRunning() { return StackChanPerception::TestWorkerRunning(); }
#else
static bool PerceptionStartTest() { return false; }
static void PerceptionStopTest() {}
static bool PerceptionTestWorkerRunning() { return false; }
#endif
DetectionTestState GetDetectionTestState() { return detection_test_state.load(); }
uint32_t DetectionTestOwner() { return detection_test_owner; }
DetectionTestConfig GetDetectionTestConfig() {
    std::lock_guard<std::mutex> lock(detection_test_config_mutex);
    if(!detection_test_loaded) {
        detection_test_config=SettingsManager::LoadDetectionTest();
        detection_test_loaded=true;
    }
    return detection_test_config;
}
static void SetDetectionTestConfig(DetectionTestConfig config) {
    std::lock_guard<std::mutex> lock(detection_test_config_mutex);
    if (++detection_test_revision==0) ++detection_test_revision;
    config.revision=detection_test_revision;
    detection_test_config=config;
    detection_test_loaded=true;
}
static bool TestAdmission() {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    auto& app=Application::GetInstance();
    auto& sc=GetStackChan();
    return enabled.load() && idle.load() && sc.hasAvatar() && !low_battery::Active() &&
        app.GetDeviceState()==kDeviceStateIdle && !app.IsAnnouncementActive() &&
        !app.IsWakeWordHandoffPending() && !app.IsWakeReplyPreparationActive() &&
        r.phase==Phase::Awake && !owns_auto.load() && !IsWakeSequenceActive() &&
        !r.cue_active && queued_cue.load()<0 && !scene_lease.pending_active.load() &&
        !manual_sleep.Pending() && !voice::IsBusy() && !voice::CurrentActivity().BlocksIndependent() &&
        r.conversation.Pose()==ConversationPose::None &&
        !sc.motion().isModifyLocked() && !sc.avatar().isModifyLocked() &&
        !tracking_controller.Active() && !tracking_controller.Stopping() &&
        !tracking_controller.PitchRequested() && !tracking_controller.SpeechPaused() &&
        !manual_motion.load() && event_runtime.manager.ResourcesAvailable(GestureEvent::kNeck) &&
        !StackChanPerception::WorkerRunning();
#else
    return false;
#endif
}
bool CanStartDetectionTest() { return !DetectionTestBusy() && TestAdmission(); }
static void ClearDetectionTest() {
    detection_test_owner=0;
    detection_test_end_queued=false;
    detection_test_hold_pending=false;
    detection_test_state.store(DetectionTestState::Idle);
}
bool StartDetectionTest(uint32_t client, const DetectionTestConfig& config) {
    if (!client || !config.Valid() || !CanStartDetectionTest()) return false;
    if (!SettingsManager::SaveDetectionTest(config)) return false;
    detection_test_owner=client;
    detection_test_refresh=GetHAL().millis();
    detection_test_state_since=detection_test_refresh;
    SetDetectionTestConfig(config);
    detection_test_state.store(DetectionTestState::Starting);
    const auto revision=GetDetectionTestConfig().revision;
    if (!Application::GetInstance().Schedule([client,revision] {
        LvglLockGuard lock;
        if (GetDetectionTestState()!=DetectionTestState::Starting ||
            DetectionTestOwner()!=client || GetDetectionTestConfig().revision!=revision) return;
        auto& app=Application::GetInstance();
        auto& sc=GetStackChan();
        event_runtime.manager.Service(GetHAL().millis());
        if (DetectionTestExpired(GetHAL().millis(),detection_test_refresh) ||
            !TestAdmission() || sc.motion().isMoving() ||
            !event_runtime.manager.ResourcesAvailable(GestureEvent::kNeck) ||
            !app.BeginPerceptionTest()) {
            ClearDetectionTest();
            return;
        }
        sc.prepareFaceTakeover();
        environment::SetIdle(false);
        wake_reply_prepare_allowed.store(false);
        wake_reply_play_allowed.store(false);
        tracking_controller.Invalidate();
        detection_test_state.store(DetectionTestState::Running);
        if (!PerceptionStartTest()) {
            app.EndPerceptionTest();
            ClearDetectionTest();
            return;
        }
        ESP_LOGI(LOG_TAG,"[DETECTION_TEST] phase=start");
    })) { ClearDetectionTest(); return false; }
    return true;
}
bool RefreshDetectionTest(uint32_t client) {
    if (!client || client!=detection_test_owner || !DetectionTestBusy()) return false;
    detection_test_refresh=GetHAL().millis();
    return true;
}
bool SaveDetectionTestDraft(const DetectionTestConfig& config) {
    if (DetectionTestBusy() || !config.Valid() || !SettingsManager::SaveDetectionTest(config)) return false;
    SetDetectionTestConfig(config);
    return true;
}
bool UpdateDetectionTest(uint32_t client, const DetectionTestConfig& config) {
    if (!DetectionTestActive() || !config.Valid() || !RefreshDetectionTest(client)) return false;
    if (!SettingsManager::SaveDetectionTest(config)) return false;
    SetDetectionTestConfig(config);
    tracking_controller.Invalidate();
    detection_test_hold_pending=true;
    return true;
}
bool StopDetectionTest(uint32_t client) {
    if (!client || client!=detection_test_owner) return false;
    if (GetDetectionTestState()==DetectionTestState::Starting) { ClearDetectionTest(); return true; }
    if (GetDetectionTestState()==DetectionTestState::Stopping) return true;
    if (!DetectionTestActive()) return false;
    detection_test_state.store(DetectionTestState::Stopping);
    detection_test_state_since=GetHAL().millis();
    tracking_controller.Invalidate();
    PerceptionStopTest();
    detection_test_hold_pending=true;
    return true;
}
static void FinishDetectionTest() {
    if (detection_test_end_queued) return;
    detection_test_end_queued=Application::GetInstance().Schedule([] {
        LvglLockGuard lock;
        if (GetDetectionTestState()!=DetectionTestState::Stopping) {
            detection_test_end_queued=false;
            return;
        }
        Application::GetInstance().EndPerceptionTest();
        ClearDetectionTest();
        ESP_LOGI(LOG_TAG,"[DETECTION_TEST] phase=stop");
    });
}
static bool TickDetectionTest(StackChan& sc, uint32_t now) {
    if (!DetectionTestBusy()) return false;
    if (DetectionTestExpired(now,detection_test_refresh) || !enabled.load() ||
        !sc.hasAvatar() || low_battery::Active() ||
        Application::GetInstance().GetDeviceState()!=kDeviceStateIdle ||
        manual_motion.load() || !WifiManager::GetInstance().IsConnected()) {
        StopDetectionTest(detection_test_owner);
    }
    if (DetectionTestActive() && !PerceptionTestWorkerRunning())
        StopDetectionTest(detection_test_owner);
    if (!DetectionTestBusy()) return false;
    if (detection_test_hold_pending && sc.hasAvatar()) {
        detection_test_hold_pending=false;
        tracking_controller.StopCorrections(sc);
    }
    // Bound Starting/Stopping so a stuck worker or a lost scheduled
    // lambda cannot block wake/touch handling forever.
    if ((GetDetectionTestState()==DetectionTestState::Starting ||
         GetDetectionTestState()==DetectionTestState::Stopping) &&
        static_cast<int32_t>(now-detection_test_state_since)>=10000) {
        ESP_LOGW(LOG_TAG,"[DETECTION_TEST] phase=force_stop state=%d",
                 static_cast<int>(GetDetectionTestState()));
        if (GetDetectionTestState()==DetectionTestState::Starting) {
            ClearDetectionTest();
            return false;
        }
        // Do not rely on the scheduled lambda here: it is part of what
        // may be stuck.
        Application::GetInstance().EndPerceptionTest();
        ClearDetectionTest();
        return false;
    }
    if (GetDetectionTestState()==DetectionTestState::Stopping) {
        if (sc.hasAvatar() && !low_battery::Active()) {
            tracking_controller.ServiceFaceEvent(sc,now);
            event_runtime.manager.ServiceCleanup(now);
        }
        if (!PerceptionTestWorkerRunning() &&
            (!sc.hasAvatar() || low_battery::Active() ||
             event_runtime.manager.Status(events::Id(events::EventType::FaceTracking))==events::State::Idle))
            FinishDetectionTest();
    } else if (DetectionTestActive() && !low_battery::Active()) {
        tracking_controller.Tick(sc,now,false);
        event_runtime.manager.ServiceCleanup(now);
    }
    if (!enabled.load() || !sc.hasAvatar()) return DetectionTestBusy();
    // Keep independent deadlines from accumulating stale work while testing.
    std::time_t epoch=std::time(nullptr);
    std::tm local{};
    const bool valid=epoch>1700000000 && epoch<=4102444800LL && localtime_r(&epoch,&local) && local.tm_year>=124;
    r.schedule.MaintainNapSchedule(now,static_cast<uint16_t>(local.tm_hour*60+local.tm_min),valid,esp_random(),true);
    r.schedule.DiscardDueTheatre(now,esp_random());
    if (const auto* cfg=voice::Current()) voice::PollMonologue(*cfg,r.phase,false,now);
    return DetectionTestBusy();
}

void Update(StackChan& sc) {
    const uint32_t now = GetHAL().millis();
    const bool test_busy=TickDetectionTest(sc,now);
    if (!enabled.load() || !sc.hasAvatar()) {
        // Stop() removes visual state before the screen is destroyed, but
        // asynchronous audio/servo acknowledgements may arrive afterward.
        // Keep their ownership/terminal cleanup alive without starting work.
        event_runtime.manager.ServiceCleanup(now);
        return;
    }
    // Advance exact receipts and physical stop acknowledgements every normal
    // owner tick, including while a cue, conversation or sleep scene returns
    // early below. Test/low-battery paths never dispatch autonomous work.
    if (test_busy || low_battery::Active()) event_runtime.manager.ServiceCleanup(now);
    else event_runtime.manager.Service(now);
    if (wake_cleanup_active.load() &&
        event_runtime.manager.Status(events::Id(events::EventType::WakeUp)) == events::State::Idle)
        wake_cleanup_active.store(false);
    if (manual_sleep.Service(now))
        ESP_LOGW(LOG_TAG, "manual sleep request expired before standby");
    if (scene_lease.manual.Expired(now)) {
        ESP_LOGW(LOG_TAG, "manual sleep scene expired before resources freed");
        scene_lease.ClearPending();
        r.schedule.ResetScene();
    }
    // Overlay lifetime is tied to scene face ownership, checked before
    // every early return below: a stranded rest/dream overlay would
    // cover the avatar mouth and lip sync would animate invisibly.
    if (!r.own_face && (r.rest || r.dream)) {
        ESP_LOGW(LOG_TAG, "[FACE] clearing stale sleep overlay");
        r.ClearVisuals();
        if (r.startled_face_active) {
            sc.avatar().leftEye().setVisible(r.startled_left_visible);
            sc.avatar().rightEye().setVisible(r.startled_right_visible);
            sc.avatar().mouth().setVisible(r.startled_mouth_visible);
            r.startled_face_active = false;
        }
    }
    if (power_manager.Tick(sc, now)) return;
    if (test_busy) return;
    quiet_mode::Tick();
    // While sleeping, the quiet mark is part of the rest face and must not
    // disappear just because an announcement/transport becomes busy.
    // Explicit wake and conversation still control their own overlay.
    const bool quiet_sleep = quiet_mode::Active() && Runtime::Sleeping(r.phase) &&
                             !wake_sequence_active.load();
    if (!quiet_sleep &&
        (!quiet_mode::Active() || !idle.load() || voice::CurrentActivity().AudioReserved() ||
         r.conversation.Pose() != ConversationPose::None ||
         wake_sequence_active.load()))
        r.SyncQuietMark(sc, false);
    const bool environment_idle = ActivityPolicy::EnvironmentAllowed(CurrentResources());
    environment::SetIdle(environment_idle);
    // Weather-change detection shares the existing one-second environment
    // tick; it never adds a fetch, worker or independent speech scheduler.
    const bool weather_check_due =
        r.environment_poll_at == 0 || now - r.environment_poll_at >= 1000;
    if (weather_check_due) {
        r.environment_poll_at = now;
        environment::Poll();
    }
    bool event = interrupted.exchange(false);
    const uint8_t wake_bits = wake_intents.exchange(0);
    const WakeReason requested = (wake_bits & 2) ? WakeReason::Word :
                                  (wake_bits & 1) ? WakeReason::Touch :
                                  (wake_bits & 4) ? WakeReason::Manual : WakeReason::None;
    const bool accepted_wake = requested != WakeReason::None &&
                                r.schedule.RequestWake(requested, now);
    if (requested != WakeReason::None) dream_remark_cancel_requested.store(true);
    if (accepted_wake || wake_sequence_active.load()) event = false;
    const bool motion_interrupted = manual_motion.exchange(false);
    if (motion_interrupted) {
        r.scene_motion.Hold();
        // A newer manual command takes precedence over ongoing animations.
        if (r.cue_active) r.scene_motion.SetRestore(false);
        queued_cue.store(-1);
    }
    if (manual_led.exchange(false)) r.led_held = true;
    // 昼寝中は一般の割り込みでシーンを破棄しない。起床要求は上で処理済み。
    if (event && r.schedule.CurrentPhase() != Phase::NapSleep && (r.own_face || r.cue_active || scene_lease.pending_active.load())) {
        if (IsSleepSceneActive() || r.phase == Phase::NightTemporary || r.phase == Phase::NightPending)
            ESP_LOGW(LOG_TAG, "[SLEEP_DIAG] reset source=interrupt phase=%d standby=%d wake_bits=%u",
                     static_cast<int>(r.phase), idle.load(), static_cast<unsigned>(wake_bits));
        r.Release(sc, true); // explicit LED/neck ownership is respected by Release
        r.FinishInterruptedCue(now);
        r.phase = Phase::Boot;
        if (!scene_lease.manual.Protected(now)) r.schedule.ResetScene();
    }
    int cue = queued_cue.exchange(-1);
    if (cue >= 0 && cue < static_cast<int>(Cue::Count)) {
        // An automatic scene that began after queueing keeps ownership.
        if (!r.own_face && !r.cue_active) {
            if (!TryStartGesture(sc, static_cast<Cue>(cue), now)) {
                int empty = -1;
                queued_cue.compare_exchange_strong(empty, cue);
            }
        } else ESP_LOGW(LOG_TAG, "cue skipped: autonomous scene is active");
    }
    tracking_controller.Tick(sc, now,
        r.cue_active || queued_cue.load() >= 0 || scene_lease.pending_active.load() || r.scene_motion.Owned() || IsWakeSequenceActive() || Runtime::Sleeping(r.phase) ||
        Runtime::SleepPreparing(r.phase));
    if (speech_effects.active) {
        if (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking)
            speech_effects.Tick(sc, now);
        else
            speech_effects.End(sc);
    }
    std::time_t epoch = std::time(nullptr);
    std::tm local{};
    const bool valid = epoch > 1700000000 && epoch <= 4102444800LL && localtime_r(&epoch, &local) && local.tm_year >= 124;
    const auto minute = static_cast<uint16_t>(valid ? local.tm_hour * 60 + local.tm_min : 0);
    if (r.cue_active) {
        r.schedule.MaintainNapSchedule(now, minute, valid, esp_random(), true);
        LogNapSchedule(r.schedule);
        r.schedule.DiscardDueTheatre(now, esp_random());
        automatic_events.Tick({r.phase, now, weather_check_due, false, false}, false);
        r.SyncQuietMark(sc, false);
        r.TickCue(sc, now);
        r.SyncWeather(sc, now, true);
        return;
    }
    // Explicit conversation state always wins over idle skits and sleep
    // previews; it is released on SPEAKING/STANDBY or other status changes.
    if (r.conversation.Pose() != ConversationPose::None) {
        r.schedule.MaintainNapSchedule(now, minute, valid, esp_random(), true);
        LogNapSchedule(r.schedule);
        r.schedule.DiscardDueTheatre(now, esp_random());
        automatic_events.Tick({r.phase, now, weather_check_due, false, false}, false);
        r.SyncQuietMark(sc, false);
        r.conversation.DrawConversation(sc, now);
        r.SyncWeather(sc, now, false);
        return;
    }

    const bool standby = idle.load();
    // Xiaozhi can already be CONNECTING/LISTENING after a wake word.
    // Preserve the brief S3 wake animation without blocking microphone I/O.
    const bool pose_standby = standby || accepted_wake || wake_sequence_active.load();
    const auto voice_activity = voice::CurrentActivity();
    const bool linked_event_pending = voice_activity.followup_pending || wake_cleanup_active.load() || manual_sleep.Pending() || queued_cue.load() >= 0;
    const bool sleep_home_ready = r.SleepHomeReady(sc, now);
    // Use the application state in addition to the display's standby flag.
    // Only consult physical motion for a due nap, avoiding periodic UART reads.
    const auto resources = CurrentResources();
    // Preserve the short circuit: do not read motion feedback unless earlier
    // admission conditions allow a due nap.
    bool nap_blocked = ActivityPolicy::NapBlocked(resources, event, accepted_wake,
        motion_interrupted, Application::GetInstance().GetDeviceState() == kDeviceStateIdle,
        sc.motion().isModifyLocked(), sc.avatar().isModifyLocked(), false);
    if (!nap_blocked && r.schedule.NapDue(now) && r.phase == Phase::Awake)
        nap_blocked = sc.motion().isMoving();
    if (scene_lease.pending && scene_lease.manual.Protected(now) &&
        r.schedule.CurrentPhase() == scene_lease.pending->phase &&
        (!valid || (!pose_standby && !wake_sequence_active.load()))) {
        // Manual sleep admitted but conversation is still draining:
        // keep the deferred scene and retry, bounded by its deadline.
        LogNapSchedule(r.schedule);
        automatic_events.Tick({r.phase, now, weather_check_due, false, false}, false);
        return;
    }
    if (scene_lease.pending && (r.schedule.CurrentPhase() != scene_lease.pending->phase ||
        !valid || (!pose_standby && !wake_sequence_active.load()))) {
        scene_lease.ClearPending();
        if (r.phase != Phase::NapWake && r.phase != Phase::NightWake && r.phase != Phase::MorningWake)
            wake_sequence_active.store(false);
        if (!valid || !pose_standby) r.schedule.ResetScene();
    }
    const bool delayed = scene_lease.pending.has_value();
    State state = delayed ? *scene_lease.pending : r.schedule.Step({now,minute,valid,pose_standby,event,esp_random(),
                                   voice_activity.AudioReserved(),
                                   linked_event_pending, sleep_home_ready, nap_blocked});
    // Keep S3's explicit "寝て良いよ" separate from temporary quiet mode.
    // Never turn off the face/neck while the Live reply is still speaking.
    bool manual_admitted = false;
    if (!delayed && manual_sleep.TryStart(r.schedule, now, minute, valid,
            standby && !event && !accepted_wake &&
            !IsWakeSequenceActive() && !voice::CurrentActivity().AudioReserved() &&
            wake_intents.load() == 0 && !r.cue_active &&
            r.conversation.Pose() == ConversationPose::None)) {
        manual_admitted = true;
        state = r.schedule.Step({now,minute,true,true,false,esp_random(),false,false,sleep_home_ready});
        ESP_LOGI(LOG_TAG, "manual sleep started: phase=%d", static_cast<int>(state.phase));
    }
    const Phase old_phase = r.phase;
    const Kind old_kind = r.kind;
    if (old_phase == Phase::NapSleep && state.phase != Phase::NapSleep && !quiet_mode::Active())
        if (const auto* config = voice::Current()) FinishNapSpeech(*config, now);
    const auto previous_dream = completed_dream.Dream();
    if (!BeginManagedScene(sc, state, now)) {
        scene_lease.Defer(state, now, manual_admitted);
        if (manual_admitted)
            ESP_LOGI(LOG_TAG, "manual sleep scene deferred: phase=%d", static_cast<int>(state.phase));
        if (state.phase == Phase::NapWake || state.phase == Phase::NightWake || state.phase == Phase::MorningWake)
            wake_sequence_active.store(true);
        // Existing clock selection remains valid; no repeat of the nap draw.
        LogNapSchedule(r.schedule);
        automatic_events.Tick({r.phase, now, weather_check_due, false, false}, false);
        return;
    }
    if (delayed) {
        r.schedule.PresentationStarted(now);
        state.phase_elapsed_ms = 0;
    }
    scene_lease.ClearPending();
    LogNapSchedule(r.schedule);
    LogNapProgress(state, r.schedule.GetConfig().nap_chance, scene_lease.token);
    if (!status_logged || now - last_status_log_at >= 60000) {
        ESP_LOGI(LOG_TAG, "runtime phase=%d kind=%d standby=%d clock_valid=%d minute=%u auto=%d",
                 static_cast<int>(state.phase), static_cast<int>(state.kind),
                 standby, valid, static_cast<unsigned>(minute), r.own_face);
        status_logged = true;
        last_status_log_at = now;
    }
    if (state.phase != old_phase || state.kind != old_kind) {
        ESP_LOGI(LOG_TAG, "phase transition %d/%d -> %d/%d standby=%d",
                 static_cast<int>(old_phase), static_cast<int>(old_kind),
                 static_cast<int>(state.phase), static_cast<int>(state.kind), standby);
    }
    // Use only a dream tied to successful sleep-talk playback in this nap.
    // Never link a non-timer wake or a dream without completed sleep talk.
    if (old_phase == Phase::NapSleep && state.phase == Phase::NapWake &&
        state.wake_reason == WakeReason::Timer) {
        CancelDreamRemark("new_wake", true);
        const auto dream = previous_dream;
        if (dream != avatar_dream::Motif::None && !quiet_mode::Active() &&
            voice::Current() && voice::Current()->timer[0] &&
            esp_random() % 100 < 30) {
            dream_remark_motif = dream;
            voice::SelectFollowup(now);
            ESP_LOGI(LOG_TAG, "dream remark selected: motif=%s", avatar_dream::Name(dream));
        } else completed_dream.Clear();
    } else if (old_phase == Phase::NapSleep && state.phase != Phase::NapSleep) {
        completed_dream.Clear();
    }
    if (Runtime::SleepYawn(old_phase) && Runtime::Sleeping(state.phase)) {
        if (sleep_home_ready)
            ESP_LOGI(LOG_TAG, "sleep prepare: movement finished before sleep");
        else
            ESP_LOGW(LOG_TAG, "sleep prepare: settle timeout; no further home command");
    }
    VoiceTick(old_phase, state, now, scene_lease.token);
    if (pending_voice_test.Active()) {
        if (pending_voice_test.Expired(now)) {
            ESP_LOGW(LOG_TAG, "[SPEECH] voice test dropped: wake did not settle");
            pending_voice_test.Clear();
        } else if ((state.phase == Phase::Awake || state.phase == Phase::NightTemporary) &&
                   old_phase == state.phase &&
                   standby && !accepted_wake && !IsWakeSequenceActive() &&
                   !IsAutonomousSceneActive() && !IsConversationFaceActive() &&
                   !voice::IsBusy()) {
            if (const auto* config = voice::Current()) {
                if (voice::Request(*config, pending_voice_test.Kind(),
                        pending_voice_test.Text(), true))
                    pending_voice_test.Clear();
            }
        }
    }
    const bool monologue_eligible = ActivityPolicy::IndependentVoiceAllowed(
        CurrentResources(), valid, event, accepted_wake,
        state.phase == Phase::Awake && old_phase == Phase::Awake);
    // Weather updates during night, nap, quiet or explicit transitions are
    // folded into the baseline, never delivered later as stale alerts.
    const bool weather_active = valid && state.phase == Phase::Awake &&
        old_phase == Phase::Awake && !quiet_mode::Active() && !event &&
        !accepted_wake && !IsWakeSequenceActive() && !manual_sleep.Pending();
    automatic_events.Tick({state.phase, now, weather_check_due, weather_active, true}, monologue_eligible);
    DreamRemarkTick(sc, state, now, event && !Application::GetInstance().IsAnnouncementActive());
    r.TickNightBacklight(now);
    if (scene_lease.token && event_runtime.manager.Status(scene_lease.token.type) == events::State::Running) {
        scene_lease.TrackMotion(sc, now, [&] {
            if (state.phase == Phase::NapWake || state.phase == Phase::NightWake || state.phase == Phase::MorningWake)
                r.TickWake(sc, state.phase_elapsed_ms);
            if (Runtime::SleepYawn(state.phase)) r.TickSleepYawn(sc, state.phase_elapsed_ms, now);
            if (state.phase == Phase::NapDrowsy && standby) r.TickNapDoze(sc, state.phase_elapsed_ms, now);
        });
    }
    wake_reply_prepare_allowed.store(state.phase == Phase::Awake);
    wake_reply_play_allowed.store(state.phase == Phase::Awake || state.phase == Phase::Theatre);
    sleep_wake_eligible.store(state.phase == Phase::NapSleep ||
                              state.phase == Phase::NightSleep ||
                              state.phase == Phase::NapYawn ||
                              state.phase == Phase::NightYawn);
    // Limit scene redraws: the app update loop may run faster than animations
    // need, while each render mutates multiple LVGL objects.
    const uint32_t draw_interval_ms =
        voice::SleepSoundPlaying() || speech_mouth::Fresh(now) ? 30 : 100;
    if (r.own_face && (r.last_draw_at == 0 || now - r.last_draw_at >= draw_interval_ms)) {
        r.Draw(sc, state);
        r.theatre.ApplyTheatreFace(sc, state);
        r.last_draw_at = now;
    }
    // During sleep, keep the quiet decoration attached to the rest face
    // regardless of speech/transport activity. Outside sleep retain the
    // original rule: hide during conversation, actions and playback.
    // Render after face updates so it follows the real mouth position.
    const bool quiet_active = quiet_mode::Active();
    const bool sleeping_quiet = quiet_active && Runtime::Sleeping(state.phase) &&
                                !wake_sequence_active.load();
    r.SyncQuietMark(sc, sleeping_quiet ||
        (quiet_active && standby && !r.cue_active &&
         r.conversation.Pose() == ConversationPose::None &&
         !voice::CurrentActivity().AudioReserved() && !r.own_speech &&
         !wake_sequence_active.load()));
    // Autonomous faces still own their full expression. Ordinary speech only
    // suppresses the cold scarf when it physically overlaps the bubble; the
    // top-left badge and top-right heat drops remain visible.
    r.SyncWeather(sc, now, r.own_face || Runtime::Sleeping(state.phase));
}

// Called by the firmware's existing WebSocket transport via a weak hook.
// Schedule is defined by the registered local wake-up clock, not the time
// the robot actually woke or whether a morning greeting was played.
bool InRegisteredWakeWindow()
{
    if (!enabled.load(std::memory_order_acquire)) return false;
    const std::time_t now = std::time(nullptr);
    if (now < 1700000000) return false;
    std::tm local{};
    if (!localtime_r(&now, &local) || local.tm_year < 124) return false;
    constexpr int kDaySeconds = 24 * 60 * 60;
    constexpr int kGroggySeconds = 15 * 60;
    const int current_second = local.tm_hour * 3600 + local.tm_min * 60 + local.tm_sec;
    const int wake_second = registered_wake_minute.load(std::memory_order_acquire) * 60;
    return (current_second - wake_second + kDaySeconds) % kDaySeconds < kGroggySeconds;
}
} // namespace stackchan::stage1

extern "C" bool stackchan_wake_groggy_active()
{
    return stackchan::stage1::InRegisteredWakeWindow();
}
