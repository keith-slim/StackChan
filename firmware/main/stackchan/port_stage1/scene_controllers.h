#pragma once
#include "port_stage1.h"
#include "stage1_clock.h"
#include "thinking_face.h"
#include "listening_nod.h"
#include "avatar_config.h"
#include "voice_client.h"
#include "../speech_mouth.h"
#include "quiet_mode.h"
#include "scene_motion_controller.h"
#include <stackchan/stackchan.h>
#include <stackchan/avatar/face_snapshot.h>
#include <hal/hal.h>
#include <esp_log.h>
#include <esp_random.h>
#include <algorithm>
#include <cmath>
#include <memory>

namespace stackchan::stage1 {
class NightBacklightController {
public:
    void RestoreNightBacklight() {
        if (night_light_off) {
            GetHAL().setBackLightBrightness(night_light_original, false);
            ESP_LOGI("STAGE1", "night sleep backlight restored: %u", night_light_original);
        }
        night_light_armed = night_light_off = false;
        night_light_due = 0;
    }
    void TickNightBacklight(uint32_t now, Phase phase) {
        if (!night_light_armed || night_light_off || phase != Phase::NightSleep ||
            static_cast<int32_t>(now - night_light_due) < 0) return;
        // Ensure the sleeping face is visible for the full grace period.
        GetHAL().setBackLightBrightness(0, false);
        night_light_off = true;
        ESP_LOGI("STAGE1", "night sleep backlight off (3s after sleep face)");
    }
    void Arm(uint32_t now) {
            night_light_original = GetHAL().getBackLightBrightness();
            night_light_armed = true;
            night_light_off = false;
            night_light_due = now + 3000; // S3 NIGHT_SLEEP_BACKLIGHT_DELAY_MS
    }
private:
    // S3 night sleep keeps its face visible for 3 s, then turns off only the
    // backlight. Never persist this transient brightness to NVS.
    bool night_light_armed = false, night_light_off = false;
    uint32_t night_light_due = 0;
    uint8_t night_light_original = 0;
};

class TheatreController {
public:
    void ApplyTheatreFace(StackChan& sc, const State& s) {
        if (s.phase != Phase::Theatre || s.kind == Kind::Yawn) return;
        // Ported from S3-stackchan AvatarBehavior::UpdateIdlePose(). The
        // original firmware's static emotions alone do not animate a skit.
        const uint32_t elapsed = s.phase_elapsed_ms;
        int y = 0, mouth = 0, size = 0;
        int eye = (s.kind == Kind::Idea || s.kind == Kind::Shy) ? 72 :
                  (s.kind == Kind::Stretch ? 35 :
                  (s.kind == Kind::Hungry ? 70 : 75));
        switch (s.kind) {
        case Kind::Sneeze:
            if (elapsed >= 600 && elapsed < 1000) { eye = 25; mouth = 35; y = -15; }
            else if (elapsed >= 1000 && elapsed < 1250) { eye = 0; mouth = 100; y = 45; }
            break;
        case Kind::Hiccup: {
            const uint32_t beat = elapsed % 750;
            if (elapsed < 2250 && beat >= 250 && beat < 400) {
                y = -40; mouth = 65; eye = 100;
            }
            break;
        }
        case Kind::Hungry:
            mouth = elapsed % 1100 < 220 ? 25 : 0;
            break;
        case Kind::Stretch:
            if (elapsed < 1700) {
                const float pulse = std::sin(elapsed * 3.141592654f / 1700.0f);
                y = -static_cast<int>(pulse * 55);
                size = static_cast<int>(pulse * 18);
                mouth = static_cast<int>(pulse * 65);
            }
            break;
        case Kind::Idea:
            if (elapsed < 600) { eye = 55; mouth = 15; }
            else if (elapsed < 1100) { eye = 100; size = 15; mouth = 45; }
            break;
        case Kind::Shy:
            eye = elapsed % 700 < 180 ? 20 : 72;
            mouth = elapsed % 900 < 350 ? 30 : 0;
            break;
        default: break;
        }
        for (auto* feature : {&sc.avatar().leftEye(), &sc.avatar().rightEye()}) {
            feature->setPosition({0, y});
            feature->setWeight(eye);
            feature->setSize(size);
            feature->setRotation(0);
        }
        sc.avatar().mouth().setPosition({0, y});
        // Single mouth writer: fresh PCM lip sync owns the weight.
        if (!speech_mouth::Fresh(GetHAL().millis()))
            sc.avatar().mouth().setWeight(mouth);
        sc.avatar().mouth().setRotation(0);
    }
};

class ConversationFaceController {
public:
    ConversationPose Pose() const { return conversation_pose; }
    bool Saved() const { return conversation_saved; }
    void Capture(StackChan& sc) {
        auto& av = sc.avatar();
        conversation_face = avatar::FaceSnapshot::Capture(av);
        conversation_saved = true;
        // Restore the entire previous expression on exit.
        av.setEmotion(avatar::Emotion::Neutral);
    }
    void End(StackChan& sc) {
        if (conversation_pose == ConversationPose::None) return;
        thinking_face.reset();
        if (conversation_saved) conversation_face.Restore(sc.avatar());
        conversation_saved = false;
        listening_nod = false;
        conversation_pose = ConversationPose::None;
    }
    void SetPose(ConversationPose pose, uint32_t now) {
        if (pose == ConversationPose::Listening) {
            thinking_face.reset();
            listening_nod = false;
        }
        conversation_pose = pose;
        conversation_at = now;
        if (pose == ConversationPose::Thinking) {
            listening_nod = true;
            listening_nod_at = now;
        }
    }
    void DrawConversation(StackChan& sc, uint32_t now) {
        auto& av = sc.avatar();
        const bool nodding = conversation_pose == ConversationPose::Thinking &&
                             listening_nod &&
                             now - listening_nod_at < avatar_nod::DURATION_MS;
        if (conversation_pose == ConversationPose::Thinking && !nodding) {
            listening_nod = false;
            // Reuse S3's dedicated eyes, mouth and three-dot thinking cloud.
            for (auto* feature : {&av.leftEye(), &av.rightEye(), &av.mouth()})
                feature->setVisible(false);
            if (!thinking_face)
                thinking_face = std::make_unique<AvatarThinkingFace>(lv_screen_active());
            thinking_face->Render(speech_mouth::Fresh(now), speech_mouth::Opening(now), now - conversation_at);
            return;
        }
        thinking_face.reset();
        for (auto* feature : {&av.leftEye(), &av.rightEye(), &av.mouth()})
            feature->setVisible(true);
        const bool blink = (now - conversation_at) % avatar_config::CONVERSATION_BLINK_PERIOD_MS >=
            avatar_config::CONVERSATION_BLINK_PERIOD_MS - avatar_config::CONVERSATION_BLINK_MS;
        const int offset = nodding ? avatar_nod::Offset(now - listening_nod_at) : 0;
        for (auto* eye : {&av.leftEye(), &av.rightEye()}) {
            eye->setPosition({0, offset});
            eye->setSize(0);
            eye->setWeight(blink && !nodding ? 0 : 100);
        }
        av.mouth().setPosition({0, nodding ? offset : 0});
        // Mouth weight belongs to the PCM follower while speech flows;
        // only close it here when no PCM is driving it.
        if (!speech_mouth::Fresh(now)) av.mouth().setWeight(0);
    }
private:
    ConversationPose conversation_pose = ConversationPose::None;
    bool conversation_saved = false;
    avatar::FaceSnapshot conversation_face;
    uint32_t conversation_at = 0, listening_nod_at = 0;
    bool listening_nod = false;
    std::unique_ptr<AvatarThinkingFace> thinking_face;
};

class SleepController {
public:
    void ResetYawn() { sleep_yawn_return_started = false; }
    void ResetDoze() { nap_doze_step = 0; nap_doze_at = 0; nap_reply_pending = false; nap_reply_retry.Clear(); }
    void ResetWake() { wake_step = 0; }
    void SetOrigin(uitk::Vector2i origin) { sleep_home_origin = origin; }
    uitk::Vector2i Origin() const { return sleep_home_origin; }
    static uitk::Vector2i Home(motion::Motion& motion) {
        const auto yaw = motion.yawServo().getAngleLimit();
        const auto pitch = motion.pitchServo().getAngleLimit();
        return {uitk::clamp(0, yaw.x, yaw.y), uitk::clamp(0, pitch.x, pitch.y)};
    }
    void MoveSleepHome(motion::Motion& motion, int numerator, int denominator,
                       uint32_t duration, uint32_t now, Phase phase, events::Token event = {}) {
        const auto home = Home(motion);
        const int yaw = sleep_home_origin.x + (home.x - sleep_home_origin.x) * numerator / denominator;
        const int pitch = sleep_home_origin.y + (home.y - sleep_home_origin.y) * numerator / denominator;
        motion.moveWithDuration(yaw, pitch, duration, now, event);
        ESP_LOGI("STAGE1", "sleep prepare: phase=%d target=(%d,%d) duration=%u",
                 static_cast<int>(phase), yaw, pitch, static_cast<unsigned>(duration));
    }
    void TickNapDoze(StackChan& sc, uint32_t elapsed, uint32_t now, bool motion_held, uint32_t drowsy_duration, events::Token event = {}) {
        if (motion_held || drowsy_duration != kNapDrowsyMs) return;
        auto& motion = sc.motion();
        if (motion.isModifyLocked() || sc.avatar().isModifyLocked()) return;
        auto& pitch = motion.pitchServo();
        const auto limit = pitch.getAngleLimit();
        // Deadlines are phase-relative, but the return is relative to actual
        // admission. A missed/failed first dip never blocks the second one.
        if (nap_doze_step == 0 && elapsed >= 5800) {
            if (elapsed >= 9700) nap_doze_step = 2;
            else if (pitch.tryGetCurrentAngle(nap_doze_pitch)) {
                pitch.moveWithDuration(std::clamp(nap_doze_pitch - 45, limit.x, limit.y), 380, now, event);
                nap_doze_at = elapsed;
                nap_doze_step = 1;
            }
        } else if (nap_doze_step == 1 && elapsed - nap_doze_at >= 560) {
            nap_doze_step = 2;
            nap_doze_at = elapsed;
            pitch.moveWithDuration(nap_doze_pitch, 270, now, event);
            sc.avatar().setEmotion(avatar::Emotion::Surprise);
            constexpr unsigned kDrowsyReplyChancePercent = 20;
            nap_reply_pending = !quiet_mode::Active() && esp_random() % 100 < kDrowsyReplyChancePercent;
        } else if (nap_doze_step == 2 && elapsed >= 10700) {
            if (elapsed >= 14500) nap_doze_step = 3;
            else if (pitch.tryGetCurrentAngle(nap_doze_pitch)) {
                pitch.moveWithDuration(std::clamp(nap_doze_pitch - 45, limit.x, limit.y), 380, now, event);
                nap_doze_at = elapsed;
                nap_doze_step = 3;
            }
        }
        if (nap_doze_step == 3 && (elapsed >= 14500 || elapsed - nap_doze_at >= 700)) {
            nap_doze_step = 4;
            sc.avatar().setEmotion(avatar::Emotion::Sleepy);
            const int target = sleep_home_origin.y + (Home(motion).y - sleep_home_origin.y) * 2 / 3;
            const uint32_t remain = kNapDrowsyMs > elapsed + 300 ? kNapDrowsyMs - elapsed - 300 : 300;
            pitch.moveWithDuration(target, remain, now, event);
        }
        if (nap_doze_step == 2 && elapsed - nap_doze_at >= 840 &&
            sc.avatar().getEmotion() == avatar::Emotion::Surprise)
            sc.avatar().setEmotion(avatar::Emotion::Sleepy);
        if (nap_reply_pending) {
            if (quiet_mode::Active() || elapsed >= 14500) nap_reply_pending = false;
            else if ((!nap_reply_retry.Armed() || nap_reply_retry.Due(now)) && !voice::IsBusy()) {
                nap_reply_retry.Arm(now, 500);
                if (const auto* config = voice::Current())
                    if (voice::RequestDrowsyReply(*config, now, event)) nap_reply_pending = false;
            }
        }
    }
    void TickSleepYawn(StackChan& sc, uint32_t elapsed, uint32_t now, bool motion_held, events::Token event = {}) {
        if (motion_held || sleep_yawn_return_started || elapsed < 1200) return;
        sleep_yawn_return_started = true;
        auto& motion = sc.motion();
        const auto home = Home(motion);
        // Leave 500ms for physical settling, not an additional sleep delay.
        const uint32_t finish = kSleepYawnMs - 500;
        motion.pitchServo().moveWithDuration(home.y, elapsed < finish ? finish - elapsed : 500, now, event);
        ESP_LOGI("STAGE1", "sleep prepare: final yawn target=(%d,%d)", home.x, home.y);
    }
    bool SleepHomeReady(StackChan& sc, uint32_t now, Phase phase, uint32_t phase_at, bool motion_held) {
        // Poll movement only at the end of the yawn. Do not block the
        // scheduler while a servo is settling or if it has stalled.
        if ((phase != Phase::NapYawn && phase != Phase::NightYawn) || motion_held) return true;
        if (now - phase_at < kSleepYawnMs || !sleep_yawn_return_started) return false;
        return !sc.motion().isMoving();
    }
    void TickWake(StackChan& sc, uint32_t elapsed, bool motion_held, Phase phase,
                  SceneMotionController& scene_motion, events::Token event = {}) {
        if (motion_held) return;
        // Staged wake movement, independent of render rate. The scheduler
        // releases ownership at 2800ms and retains the existing final restore.
        if (elapsed >= 1100 && wake_step == 0) {
            wake_step = 1;
            if (phase == Phase::MorningWake)
                sc.avatar().setEmotion(avatar::Emotion::Neutral);
            sc.motion().moveRelativeFrom(scene_motion.Saved(), 0, 35, 190, event);
        }
        if (elapsed >= 2050 && wake_step == 1) {
            wake_step = 2;
            sc.motion().moveRelativeFrom(scene_motion.Saved(), 0, 0, 180, event);
            // The final wake step already requests the saved position.
            // Avoid commanding that same pose again on scene release.
            scene_motion.SetRestore(false);
        }
    }
private:
    uitk::Vector2i sleep_home_origin{0, 0};
    bool sleep_yawn_return_started = false;
    uint8_t nap_doze_step = 0;
    uint32_t nap_doze_at = 0;
    bool nap_reply_pending = false;
    events::EventScheduler::Deadline nap_reply_retry;
    int nap_doze_pitch = 0;
    uint8_t wake_step = 0;
};
} // namespace stackchan::stage1
