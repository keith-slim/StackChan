#pragma once
#include <cstring>
#include "perception_mailbox.h"
#include "../motion/measured_pose_history.h"
#include "conversation_perception_policy.h"
#include "port_stage1.h"
#include "../events/core/controller_events.h"
#include <stackchan/stackchan.h>
#include <stackchan/avatar/skins/default/default.h>
#include <stackchan/avatar/decorators/decorators.h>
#include <hal/hal.h>
#include <application.h>
#include <esp_log.h>
#include <esp_random.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>

namespace stackchan::stage1 {
// The same owned command and feedback path is used by yaw and pitch search.
constexpr int kPerceptionRate = 200; // tenths of a degree per second
constexpr int kFaceTrackingRate = 300; // face following only
constexpr int kFacePitchSearchRate = 200; // vertical face search only
constexpr int kPersonSearchRate = 400; // horizontal search only
// Physical servo resolution and settled offset differ by axis (0.1-degree units).
constexpr int kYawArrivalTolerance = 30;
constexpr int kPitchArrivalTolerance = 20;
// Yaw stopped 1.2-1.8 degrees short in the measured native sweeps.
// Use a 2-degree outward command allowance inside the existing mechanical limits.
constexpr int kYawEndpointAllowance = 20;
static bool search_arrived(int actual, int target, int tolerance) {
    return std::abs(actual - target) <= tolerance;
}
static int search_endpoint_command(int target, int direction, int allowance, int lower, int upper) {
    return std::clamp(target + direction * allowance, lower, upper);
}
struct OwnedTracking {
    bool commanded = false;
    uint32_t revision = 0;
    uint32_t last_poll = 0, last_sample = 0;
    int last_angle = 0;
    bool sampled = false;
    uint32_t stationary_since = 0;
    int stationary_angle = 0;
    bool stationary = false;
    ServoCompletion completion;
    void Issue(motion::Servo& servo, int target, uint32_t now, int rate = kPerceptionRate,
               const int* measured_start = nullptr) {
        revision = servo.trackWithSpeed(target, rate, measured_start);
        completion.Capture(servo, now);
        commanded = true;
        last_poll = now;
        sampled = false;
        stationary = false;
    }
    bool Superseded(motion::Servo& servo) const {
        return commanded && servo.getCommandRevision() != revision;
    }
    void Stop(motion::Servo& servo, const int* measured_stop = nullptr) {
        if (commanded && !Superseded(servo)) {
            servo.stopTrackingIfOwned(revision, measured_stop);
            // Observe the existing hold command until actual movement stops.
            completion.Capture(servo, GetHAL().millis());
        }
        commanded = false;
        sampled = false;
    }
    bool Sample(motion::Servo& servo, uint32_t now, int& angle, const char* axis) {
        // Use the same feedback interval as the existing torque check.
        if (now - last_poll < 200) return false;
        last_poll = now;
        if (!servo.tryGetCurrentAngle(angle)) {
            stationary = false;
            return false;
        }
        if (!stationary || std::abs(angle - stationary_angle) > 5) {
            stationary = true;
            stationary_since = now;
            stationary_angle = angle;
        }
        // Routine samples are kept for the existing stall/arrival logic,
        // not printed individually. Faults and sweep boundaries still log.
        (void)axis;
        sampled = true;
        last_sample = now;
        last_angle = angle;
        return true;
    }
    bool Stalled(uint32_t now) const {
        return stationary && now - stationary_since >= 750;
    }
};
struct PersonSearch : OwnedTracking {
    enum Phase { First = 1, Reverse, Return };
    Phase phase = First;
    enum class Finish { None, Turn, End };
    Finish finish = Finish::None;
    int finish_angle = 0;
    bool abnormal_end = false;
    int direction = 1, origin = 0, target = 0;
    bool running = false;
    bool pausing = false;
    uint32_t epoch = 0;
    bool StopOwned(StackChan& sc) {
        if (!commanded) return true;
        if (!sc.motion().yawServo().stopHardwareSweep(revision)) return false;
        commanded = false;
        sampled = false;
        return true;
    }
    bool End(StackChan& sc, bool stop, std::atomic<bool>& search_active) {
        if (stop && !StopOwned(sc)) return false;
        *this = PersonSearch{};
        search_active.store(false);
        return true;
    }
    void Pause(StackChan& sc) {
        if (!running || !commanded) return;
        if (!Superseded(sc.motion().yawServo())) sc.motion().yawServo().requestHardwareStop("pause");
        pausing = !StopOwned(sc);
    }
};
struct FacePitchSearch : OwnedTracking {
    bool upward = true;
    void Pause(StackChan& sc) { Stop(sc.motion().pitchServo()); }
};
class GazeController;
class TrackingController {
public:
    explicit TrackingController(std::atomic<uint32_t>& motion_epoch) : motion_epoch_(motion_epoch) {}
    // Requests can arrive from the perception worker. Only Tick and the
    // existing LVGL task touch servo commands; no new worker is created.
    void Invalidate() { perception_looks.Invalidate(); }
    uint32_t Generation() const { return perception_looks.Generation(); }
    bool Pending() const { return perception_looks.Pending(); }
    uint32_t EyeContactAt() const { return eye_contact_at.load(); }
    void NoteEyeContact(bool contact, uint32_t captured) { eye_contact_at.store(contact ? captured : 0); }
    bool SpeechPaused() const { return speech_tracking_paused.load(); }
    void SetSpeechPaused(bool paused) { speech_tracking_paused.store(paused); }
    bool Active() const { return search_active.load(); }
    bool Stopping() const { return search_cancel.load(); }
    bool PitchRequested() const { return face_pitch_requested.load(); }
    void Reset() {
        ReportCorrections(GetHAL().millis(),true);
        speech_tracking_paused.store(false);
        if (!person_event_) person_search = PersonSearch{};
        if (!face_event_) {
            face_pitch_search = FacePitchSearch{};
            perception_yaw = OwnedTracking{};
            perception_pitch = OwnedTracking{};
            wake_pitch_completion_.Reset();
        }
        face_pitch_requested.store(false);
        search_start.store(0); search_cancel.store(false); search_active.store(false);
        wake_pitch_pending.store(false);
    }
    void RestoreExternalPower() {
        speech_tracking_paused.store(false);
        search_cancel.store(false);
        if (!person_event_) person_search = PersonSearch{};
        if (!face_event_) face_pitch_search = FacePitchSearch{};
        perception_looks.Invalidate();
    }
    void StopCorrections(StackChan& sc, const int* measured_yaw = nullptr) {
        perception_yaw.Stop(sc.motion().yawServo(), measured_yaw);
        perception_pitch.Stop(sc.motion().pitchServo());
    }
    void PauseAll(StackChan& sc) {
        perception_looks.Invalidate();
        person_search.Pause(sc);
        ReleasePersonYaw();
        face_pitch_search.Pause(sc);
        StopCorrections(sc);
    }
    void PausePitchAndCorrections(StackChan& sc) {
        face_pitch_search.Pause(sc);
        StopCorrections(sc);
    }
    bool EndPerson(StackChan& sc, bool stop) {
        return EndPersonEvent(sc, stop, GetHAL().millis(), events::Result::Canceled);
    }
    void RequestWakePitch() {
        last_yaw_direction.store(0);
        wake_pitch_pending.store(true);
    }
    void StartPerson(int request) {
        perception_looks.Invalidate();
        search_active.store(true);
        search_start_epoch.store(motion_epoch_.load());
        search_start.store(request);
    }
    void StartPitch() {
        perception_looks.Invalidate();
        face_pitch_epoch.store(motion_epoch_.load());
        face_pitch_requested.store(true);
    }
    void StopPitch() { if (face_pitch_requested.exchange(false)) perception_looks.Invalidate(); }
    void StopPerson() {
        perception_looks.Invalidate();
        StopPitch();
        wake_pitch_pending.store(false);
        search_start.store(0);
        search_cancel_tick.store(GetHAL().millis());
        search_cancel.store(true);
        ESP_LOGI("STAGE1", "[SWEEP_STOP_REQUEST] tick=%lu", static_cast<unsigned long>(search_cancel_tick.load()));
        search_active.store(false);
    }
    bool Publish(int yaw_delta, int pitch_delta, bool face_tracking, uint32_t captured, uint32_t generation,
                 uint32_t max_age_ms = kPerceptionMaxAgeMs, int64_t pose_us = -1) {
        if (speech_tracking_paused.load() || search_active.load() || search_cancel.load()) return false;
        const uint32_t now = GetHAL().millis();
        if (pose_us >= 0 && static_cast<uint32_t>(pose_us/1000)-captured > now-captured) pose_us = -1;
        return perception_looks.Publish({std::clamp(yaw_delta, -900, 900),
            std::clamp(pitch_delta, -450, 450), face_tracking, captured, generation, max_age_ms, pose_us}, now);
    }
    void ServiceFaceEvent(StackChan& sc, uint32_t now) {
        if (!face_event_) return;
        if (ManagedEvents().Status(events::Id(events::EventType::FaceTracking)) != events::State::Running) return;
        const auto settled = FaceSettled(sc, now);
        if (settled & kYaw) ManagedEvents().ReleaseOptional(face_event_, kYaw);
        if (settled & kPitch) ManagedEvents().ReleaseOptional(face_event_, kPitch);
        if (settled == (kYaw | kPitch) && !face_pitch_requested.load() && !wake_pitch_pending.load())
            ManagedEvents().Complete(face_event_, now);
    }
    void Tick(StackChan& sc, uint32_t now, bool motion_interrupted,
              bool scene_blocked, GazeController& gaze);
private:
    static constexpr auto kYaw = events::Mask(events::Resource::ServoYaw);
    static constexpr auto kPitch = events::Mask(events::Resource::ServoPitch);
    events::ResourceMask FaceSettled(StackChan& sc, uint32_t now) {
        auto& motion = sc.motion();
        const bool yaw = perception_yaw.completion.Poll(motion.yawServo(), now);
        const bool pitch_correction = perception_pitch.completion.Poll(motion.pitchServo(), now);
        const bool pitch_search = face_pitch_search.completion.Poll(motion.pitchServo(), now);
        const bool wake_pitch = wake_pitch_completion_.Poll(motion.pitchServo(), now);
        if (yaw) perception_yaw.commanded = false;
        if (pitch_correction) perception_pitch.commanded = false;
        return (yaw ? kYaw : 0) | (pitch_correction && pitch_search && !face_pitch_search.commanded && wake_pitch ? kPitch : 0);
    }
    bool AcquireFaceAxis(StackChan& sc, uint32_t now, events::ResourceMask axis) {
        if (!face_event_ && !ManagedControllers().face_tracking.Offer(ManagedEvents(), now,
            [&](const events::Context&) {
                face_owner_ = &sc;
                return events::Result::Running;
            }, &face_event_, this,
            [](void* owner, const events::Context& context, events::Result result) {
                auto* self = static_cast<TrackingController*>(owner);
                if (self->face_owner_) {
                    if (result != events::Result::Completed) {
                        self->face_pitch_search.Pause(*self->face_owner_);
                        self->StopCorrections(*self->face_owner_);
                    }
                    if (self->FaceSettled(*self->face_owner_, context.now) != (kYaw | kPitch)) return false;
                }
                self->face_owner_ = nullptr;
                self->face_event_ = {};
                return true;
            })) return false;
        return ManagedEvents().AcquireOptional(face_event_, axis);
    }
    struct CorrectionStats {
        unsigned count=0, face=0, body=0, pose=0, suppressed=0;
        uint64_t distance=0;
        unsigned maximum=0;
        int first=0, last=0;
        void Add(int actual,int target,bool is_face,bool pose_ok,bool stopped) {
            if(!count) first=actual;
            ++count; last=target;
            if(is_face) ++face; else ++body;
            if(pose_ok) ++pose;
            if(stopped) ++suppressed;
            const auto d=static_cast<unsigned>(std::abs(target-actual));
            distance+=d;
            maximum=std::max(maximum,d);
        }
    };
    CorrectionStats correction_stats_[2]{};
    uint32_t correction_started_=0;
    void RecordCorrection(bool yaw_axis,int actual,int target,bool face,bool pose_ok,bool stopped,uint32_t now) {
        if(!correction_stats_[0].count && !correction_stats_[1].count) correction_started_=now;
        correction_stats_[yaw_axis?0:1].Add(actual,target,face,pose_ok,stopped);
    }
    void ReportCorrections(uint32_t now,bool final) {
        if(!final && now-correction_started_<1000) return;
        for(unsigned i=0;i<2;++i) {
            auto& v=correction_stats_[i];
            if(!v.count) continue;
            ESP_LOGI("STAGE1","[TRACK_CORRECTION_SUM] axis=%s span=%lu n=%u face=%u body=%u pose=%u suppressed=%u first=%d target=%d avg=%u max=%u final=%d",
                     i==0?"yaw":"pitch",static_cast<unsigned long>(now-correction_started_),
                     v.count,v.face,v.body,v.pose,v.suppressed,v.first,v.last,
                     static_cast<unsigned>(v.distance/v.count),v.maximum,final);
            v={};
        }
    }
    events::Token face_event_;
    StackChan* face_owner_ = nullptr;
    ServoCompletion wake_pitch_completion_;
    bool BeginPersonEvent(StackChan& sc, uint32_t now) {
        if (person_event_) return ManagedEvents().Status(events::Id(events::EventType::PersonSearch)) == events::State::Running;
        const auto parent = ManagedEvents().External().Current(events::Id(events::EventType::Conversation));
        return ManagedControllers().person_search.Offer(ManagedEvents(), now,
            [&](const events::Context&) {
                person_owner_ = &sc;
                return events::Result::Running;
            }, &person_event_, this,
            [](void* owner, const events::Context&, events::Result) {
                auto* self = static_cast<TrackingController*>(owner);
                // Keep the lease until the original native stop ACK succeeds.
                if (self->person_owner_ && !self->person_search.End(*self->person_owner_, true, self->search_active))
                    return false;
                self->person_owner_ = nullptr;
                self->person_event_ = {};
                return true;
            }, parent, parent ? events::Dependency::Concurrent : events::Dependency::AfterSuccess);
    }
    bool EndPersonEvent(StackChan& sc, bool stop, uint32_t now, events::Result result) {
        if (!person_search.End(sc, stop, search_active)) return false;
        if (person_event_) ManagedEvents().Complete(person_event_, now, result);
        return true;
    }
    bool AcquirePersonYaw() {
        return person_event_ && ManagedEvents().AcquireOptional(person_event_, PersonSearchEvent::kYaw);
    }
    void ReleasePersonYaw() {
        if (person_event_ && !person_search.commanded)
            ManagedEvents().ReleaseOptional(person_event_, PersonSearchEvent::kYaw);
    }
    events::Token person_event_;
    StackChan* person_owner_ = nullptr;
    std::atomic<uint32_t>& motion_epoch_;
    PerceptionMailbox perception_looks;
    std::atomic<uint32_t> eye_contact_at{0};
    std::atomic<bool> speech_tracking_paused{false};
    // Worker publishes requests/results; only the existing Stage1 update owns servos.
    std::atomic<uint32_t> search_start_epoch{0};
    std::atomic<int> search_start{0}; // signed DOA or a reserved search request
    std::atomic<int> last_yaw_direction{0}; // fallback only; never overrides a visual side
    std::atomic<bool> search_cancel{false};
    std::atomic<uint32_t> search_cancel_tick{0};
    std::atomic<bool> search_active{false};
    std::atomic<bool> wake_pitch_pending{false};
    OwnedTracking perception_yaw, perception_pitch;
    PersonSearch person_search;
    std::atomic<bool> face_pitch_requested{false};
    std::atomic<uint32_t> face_pitch_epoch{0};
    FacePitchSearch face_pitch_search;
};
class GazeController {
public:
    void SetEnabled(bool enabled) { gaze_enabled = enabled; }
    bool Enabled() const { return gaze_enabled; }
    void BeginListening() {
        gaze_listening = true;
        eye_contact_since = 0;
        averted_this_listen = false;
    }
    void EndListening() { gaze_listening = false; }
    void StopListeningGlance(motion::Servo& yaw, TrackingController& tracking, const char* result = "canceled",
                              const int* measured_stop = nullptr) {
        StopOwned(yaw, tracking, result, measured_stop);
        if (gaze_event_) ManagedEvents().Complete(gaze_event_, GetHAL().millis(),
            std::strcmp(result, "completed") == 0 ? events::Result::Completed :
            std::strcmp(result, "timeout") == 0 ? events::Result::TimedOut : events::Result::Canceled);
    }
    bool TickListeningGlance(StackChan& sc, uint32_t now, bool available, TrackingController& tracking) {
        constexpr int kGlanceAngle = 450; // 45 degrees in servo angle units
        constexpr uint32_t kGlanceHoldMs = 1000, kGlanceArrivalTimeoutMs = 3000;
        auto& motion = sc.motion();
        auto& yaw = motion.yawServo();
        if (!gaze_enabled || !available || !gaze_listening) {
            eye_contact_since = 0;
            StopListeningGlance(yaw, tracking);
            return false;
        }
        if (gaze_yaw.commanded) {
            if (gaze_yaw.Superseded(yaw)) {
                StopListeningGlance(yaw, tracking);
                return false;
            }
            const auto elapsed = now - gaze_phase_at;
            if (gaze_phase == GlancePhase::Holding) {
                if (elapsed >= kGlanceHoldMs) {
                    gaze_yaw.Issue(yaw, gaze_origin, now, kFaceTrackingRate);
                    gaze_phase = GlancePhase::Returning;
                    gaze_phase_at = now;
                    ESP_LOGI("STAGE1", "[SERVO_GAZE] phase=return axis=yaw target=%d rate=%d",
                             gaze_origin, kFaceTrackingRate);
                }
                return true;
            }
            const bool returning = gaze_phase == GlancePhase::Returning;
            if (now - gaze_yaw.last_poll >= 200) {
                gaze_yaw.last_poll = now;
                int actual = 0;
                if (yaw.tryGetCurrentAngle(actual)) {
                    const bool settled = gaze_yaw.sampled && std::abs(actual - gaze_yaw.last_angle) <= 5;
                    gaze_yaw.last_angle = actual;
                    gaze_yaw.sampled = true;
                    if (search_arrived(actual, returning ? gaze_origin : gaze_target, kYawArrivalTolerance)) {
                        if (returning) {
                            StopListeningGlance(yaw, tracking, "completed", &actual);
                            return false;
                        }
                        if (settled) {
                            gaze_phase = GlancePhase::Holding;
                            gaze_phase_at = GetHAL().millis();
                            ESP_LOGI("STAGE1", "[SERVO_GAZE] phase=hold axis=yaw actual=%d target=%d",
                                     actual, gaze_target);
                            return true;
                        }
                    }
                } else {
                    gaze_yaw.sampled = false;
                }
            }
            if (elapsed >= kGlanceArrivalTimeoutMs) {
                StopListeningGlance(yaw, tracking, "timeout");
                return false;
            }
            return true;
        }
        const uint32_t contact = tracking.EyeContactAt();
        if (!contact || static_cast<int32_t>(now - contact) > 700) {
            eye_contact_since = 0;
            return false;
        }
        if (!eye_contact_since) eye_contact_since = now;
        if (gaze_event_ || averted_this_listen || now - eye_contact_since < 2200 ||
            (last_averted_at && now - last_averted_at < 12000)) return false;

        if (!yaw.tryGetCurrentAngle(gaze_origin)) {
            eye_contact_since = 0;
            return false;
        }
        const auto limits = yaw.getAngleLimit();
        gaze_origin = std::clamp(gaze_origin, limits.x, limits.y);
        const bool can_turn_left = gaze_origin - limits.x >= kGlanceAngle;
        const bool can_turn_right = limits.y - gaze_origin >= kGlanceAngle;
        if (!can_turn_left && !can_turn_right) {
            eye_contact_since = 0;
            return false;
        }
        const bool turn_right = can_turn_right && (!can_turn_left || (esp_random() & 1));
        gaze_target = gaze_origin + (turn_right ? kGlanceAngle : -kGlanceAngle);
        // 顔追従の指示を破棄し、首が戻るまで上下左右の追従を保留する。
        tracking.Invalidate();
        tracking.StopCorrections(sc, &gaze_origin);
        tracking.ServiceFaceEvent(sc, now);
        if (!ManagedControllers().gaze_aversion.Offer(ManagedEvents(), now,
            [&](const events::Context&) {
                gaze_servo_ = &yaw;
                gaze_tracking_ = &tracking;
                gaze_yaw.Issue(yaw, gaze_target, now, kFaceTrackingRate, &gaze_origin);
                return events::Result::Running;
            }, &gaze_event_, this,
            [](void* owner, const events::Context& context, events::Result) {
                auto* self = static_cast<GazeController*>(owner);
                if (self->gaze_servo_) {
                    self->StopOwned(*self->gaze_servo_, *self->gaze_tracking_, "canceled", nullptr);
                    if (!self->gaze_yaw.completion.Poll(*self->gaze_servo_, context.now)) return false;
                }
                self->gaze_servo_ = nullptr;
                self->gaze_tracking_ = nullptr;
                self->gaze_event_ = {};
                return true;
            })) return false;
        averted_this_listen = true;
        last_averted_at = now;
        gaze_phase = GlancePhase::Turning;
        gaze_phase_at = now;
        const bool blush = (esp_random() & 1) != 0;
        if (blush && sc.avatar().getEmotion() != avatar::Emotion::Happy &&
            (DisplayFaceOwned() || ManagedEvents().AcquireOptional(gaze_event_, events::Mask(events::Resource::Expression)))) {
            auto& avatar = static_cast<avatar::DefaultAvatar&>(sc.avatar());
            gaze_blush = std::make_unique<avatar::ShyDecorator>(avatar.getPanel()->get());
        }
        ESP_LOGI("STAGE1", "[SERVO_GAZE] phase=start axis=yaw from=%d target=%d rate=%d",
                 gaze_origin, gaze_target, kFaceTrackingRate);
        ESP_LOGI("STAGE1", "[GAZE] phase=started blush=%d", blush);
        return true;
    }
private:
    void StopOwned(motion::Servo& yaw, TrackingController& tracking, const char* result,
                   const int* measured_stop) {
        if (!gaze_yaw.commanded) return;
        gaze_yaw.Stop(yaw, measured_stop);
        gaze_blush.reset();
        tracking.Invalidate();
        ESP_LOGI("STAGE1", "[SERVO_GAZE] phase=end axis=yaw result=%s", result);
        ESP_LOGI("STAGE1", "[GAZE] phase=ended result=%s", result);
    }
    events::Token gaze_event_;
    motion::Servo* gaze_servo_ = nullptr;
    TrackingController* gaze_tracking_ = nullptr;
    uint32_t eye_contact_since = 0, last_averted_at = 0;
    OwnedTracking gaze_yaw;
    std::unique_ptr<avatar::ShyDecorator> gaze_blush;
    enum class GlancePhase : uint8_t { Turning, Holding, Returning };
    GlancePhase gaze_phase = GlancePhase::Turning;
    uint32_t gaze_phase_at = 0;
    int gaze_origin = 0, gaze_target = 0;
    bool gaze_enabled = false, gaze_listening = false, averted_this_listen = false;
};

inline void TrackingController::Tick(StackChan& sc, uint32_t now, bool motion_interrupted,
                              bool scene_blocked, GazeController& gaze) {
    // Handle search before ordinary corrections, so detection cancels the
    // sweep even when the detected face needs no positional correction.
    auto& ps = person_search;
    auto& search_motion = sc.motion();
    ServiceFaceEvent(sc, now);
    auto& search_yaw = search_motion.yawServo();
    search_yaw.setSweepCancelFlag(&search_cancel);
    const auto search_limits = search_yaw.getAngleLimit();
    const int search_margin = std::min(200, (search_limits.y - search_limits.x) / 2);
    const int sweep_left = search_limits.x + search_margin;
    const int sweep_right = search_limits.y - search_margin;
    auto& app = Application::GetInstance();
    const auto device_state = app.GetDeviceState();
    ReportCorrections(now,!ConversationPerceptionAllowed(device_state,app.IsStandaloneSpeechActive()));
    const bool search_blocked = (device_state == kDeviceStateSpeaking &&
        !ConversationPerceptionAllowed(device_state, app.IsStandaloneSpeechActive())) || speech_tracking_paused.load() ||
        scene_blocked || search_motion.isModifyLocked() || sc.avatar().isModifyLocked();
    const bool can_glance = device_state == kDeviceStateListening && !search_blocked &&
        !motion_interrupted && !ps.running && !search_start.load() && !search_cancel.load() &&
        !face_pitch_requested.load() && !face_pitch_search.commanded && !wake_pitch_pending.load();
    const bool gaze_moving = gaze.TickListeningGlance(sc, now, can_glance, *this);
    if (search_cancel.load()) {
        perception_looks.Invalidate();
        if (EndPersonEvent(sc, true, now, events::Result::Canceled)) {
            perception_yaw.Stop(search_yaw);
            perception_pitch.Stop(search_motion.pitchServo());
            ESP_LOGI("STAGE1", "[SWEEP_DETECT_STOP] elapsed_ms=%lu", static_cast<unsigned long>(GetHAL().millis() - search_cancel_tick.load()));
            search_cancel.store(false);
        }
    }
    if (!search_blocked && !gaze_moving && wake_pitch_pending.load() && AcquireFaceAxis(sc, now, kPitch)) {
        if (wake_pitch_pending.exchange(false)) {
            const auto pitch_limits = search_motion.pitchServo().getAngleLimit();
            const int target = std::clamp(100, pitch_limits.x, pitch_limits.y);
            search_motion.movePitchWithSpeed(target, 150);
            wake_pitch_completion_.Capture(search_motion.pitchServo(), now);
            ESP_LOGI("STAGE1", "[PERSON_SEARCH] wake pitch=%d", target);
        }
    }
    const int start = (search_blocked || gaze_moving || search_cancel.load()) ? 0 : search_start.exchange(0);
    if (start != 0 && !EndPersonEvent(sc, true, now, events::Result::Canceled)) search_start.store(start);
    else if (start != 0 && !BeginPersonEvent(sc, now)) search_start.store(start);
    else if (start != 0) {
        perception_yaw.Stop(search_yaw);
        perception_pitch.Stop(search_motion.pitchServo());
        const auto request = DecodePersonSearch(start);
        const bool resume = request.resume;
        const int delta = request.delta;
        perception_looks.Invalidate();
        ps.running = true;
        ps.direction = request.Direction(last_yaw_direction.load());
        int measured_origin = 0;
        if (!search_yaw.tryGetCurrentAngle(measured_origin)) {
            EndPersonEvent(sc, false, now, events::Result::Failed);
            search_start.store(start);
        }
        ps.origin = std::clamp(measured_origin + delta, search_limits.x, search_limits.y);
        ps.target = ps.direction > 0 ? sweep_right : sweep_left;
        // Already at or beyond the first boundary: start the opposite leg.
        // Keep the original origin and first-direction semantics for the return.
        if (ps.running && (ps.direction > 0 ? measured_origin >= sweep_right - kYawArrivalTolerance
                                            : measured_origin <= sweep_left + kYawArrivalTolerance)) {
            ps.phase = PersonSearch::Reverse;
            ps.target = ps.direction > 0 ? sweep_left : sweep_right;
        }
        ps.epoch = search_start_epoch.load();
        search_active.store(true);
        if (ps.running) ESP_LOGI("STAGE1", "[PERSON_SEARCH] start direction=%d phase=%d target=%d return=%d limits=%d,%d resume=%d rate=%d side=%d",
                 ps.phase == PersonSearch::Reverse ? -ps.direction : ps.direction, ps.phase, ps.target, ps.origin, search_limits.x, search_limits.y, resume, kPersonSearchRate, static_cast<int>(request.side));
    }
    if (ps.running && !search_cancel.load()) {
        if (ps.epoch != motion_epoch_.load()) {
            // An epoch can change before an explicit actuator command arrives.
            // Stop the native sweep if we still own it; otherwise respect the new owner.
            EndPersonEvent(sc, !ps.Superseded(search_yaw), now, events::Result::Canceled);
        } else if (search_blocked || ps.pausing) {
            ps.Pause(sc);
            ReleasePersonYaw();
            if (!ps.commanded) ps.pausing = false;
        } else {
            int current = 0;
            if (ps.Superseded(search_yaw)) {
                if (ps.finish == PersonSearch::Finish::End) {
                    ESP_LOGI("STAGE1", "[PERSON_SEARCH] %s actual=%d target=%d ownership_released=1", ps.abnormal_end ? "aborted: stationary" : "arrival recorded", ps.finish_angle, ps.target);
                } else ESP_LOGI("STAGE1", "[PERSON_SEARCH] cancelled: revision=%u current=%u", ps.revision, search_yaw.getCommandRevision());
                const auto outcome = ps.finish == PersonSearch::Finish::End
                    ? (ps.abnormal_end ? events::Result::Failed : events::Result::Completed)
                    : events::Result::Canceled;
                EndPersonEvent(sc, false, now, outcome); // stall protection or another owner
            } else if (ps.finish == PersonSearch::Finish::None && ps.commanded &&
                       ps.Sample(search_yaw, now, current, "yaw")) {
                // Compare actual feedback to the logical boundary, not the
                // compensated physical command. Normal endpoint settlement is arrival.
                const bool reached = search_arrived(current, ps.target, kYawArrivalTolerance);
                if (!reached && ps.Stalled(now)) {
                    ESP_LOGW("STAGE1", "[SWEEP_STATIONARY] yaw=%d target=%d phase=%d", current, ps.target, ps.phase);
                    ps.finish = PersonSearch::Finish::End;
                    ps.abnormal_end = true;
                    ps.finish_angle = current;
                } else if (reached) {
                    ps.finish = ps.phase == PersonSearch::Return
                        ? PersonSearch::Finish::End : PersonSearch::Finish::Turn;
                    ps.finish_angle = current;
                }
            }
            if (ps.running && ps.finish == PersonSearch::Finish::End) {
                if (ps.commanded) search_yaw.requestHardwareStop(ps.abnormal_end ? "search_stalled" : "search_complete");
                if (ps.StopOwned(sc)) {
                    ESP_LOGI("STAGE1", "[PERSON_SEARCH] %s actual=%d target=%d", ps.abnormal_end ? "aborted: stationary" : "complete", ps.finish_angle, ps.target);
                    const auto outcome = ps.abnormal_end ? events::Result::Failed : events::Result::Completed;
                    EndPersonEvent(sc, false, now, outcome);
                }
            } else if (ps.running && ps.finish == PersonSearch::Finish::Turn && !search_cancel.load()) {
                const auto next_phase = ps.phase == PersonSearch::First ? PersonSearch::Reverse : PersonSearch::Return;
                const int next_target = next_phase == PersonSearch::Reverse
                    ? (ps.direction > 0 ? sweep_left : sweep_right) : ps.origin;
                // A direct retarget replaces the previous position instruction.
                // Never insert a hold command in between the two segments.
                const int command_target = next_phase == PersonSearch::Return ? next_target
                    : search_endpoint_command(next_target, -ps.direction, kYawEndpointAllowance, search_limits.x, search_limits.y);
                if (AcquirePersonYaw() && search_yaw.startHardwareSweep(command_target, kPersonSearchRate, ps.revision, ps.commanded)) {
                    ps.commanded = true;
                    ps.phase = next_phase;
                    ps.target = next_target;
                    ps.finish = PersonSearch::Finish::None;
                    ps.last_poll = now;
                    ps.sampled = false;
                    ps.stationary = false;
                    last_yaw_direction.store(next_target < ps.finish_angle ? -1 : 1);
                    ESP_LOGI("STAGE1", "[PERSON_SEARCH] phase=%d yaw=%d target=%d command=%d tolerance=%d", ps.phase, ps.finish_angle, ps.target, command_target, kYawArrivalTolerance);
                }
            }
            // Initial move and each reversal use the same command path.
            // Issue the next target in this update, without a wait state.
            if (ps.running && !ps.commanded && ps.finish == PersonSearch::Finish::None && !search_cancel.load()) {
                ps.target = std::clamp(ps.target, search_limits.x, search_limits.y);
                // Preserve the direction of the segment actually issued, including reversals.
                const int direction = ps.phase == PersonSearch::Reverse ? -ps.direction : ps.direction;
                if (ps.phase != PersonSearch::Return) {
                    last_yaw_direction.store(direction);
                } else {
                    int actual = 0;
                    if (search_yaw.tryGetCurrentAngle(actual) && actual != ps.target)
                        last_yaw_direction.store(ps.target < actual ? -1 : 1);
                }
                const int command_target = ps.phase == PersonSearch::Return ? ps.target
                    : search_endpoint_command(ps.target, direction, kYawEndpointAllowance, search_limits.x, search_limits.y);
                if (AcquirePersonYaw() && search_yaw.startHardwareSweep(command_target, kPersonSearchRate, ps.revision)) {
                    ps.commanded = true;
                    ps.last_poll = now;
                    ps.sampled = false;
                    ps.stationary = false;
                    ESP_LOGI("STAGE1", "[PERSON_SEARCH] segment phase=%d target=%d command=%d tolerance=%d", ps.phase, ps.target, command_target, kYawArrivalTolerance);
                } else ReleasePersonYaw();
            }
        }
    }
    // Body found: keep yaw fixed and sweep pitch using the shared smooth rate limiter.
    auto& fps = face_pitch_search;
    auto& search_pitch = search_motion.pitchServo();
    if (device_state == kDeviceStateIdle || Application::GetInstance().GetDeviceState() == kDeviceStateIdle)
        face_pitch_requested.store(false);
    if (!face_pitch_requested.load() || face_pitch_epoch.load() != motion_epoch_.load()) {
        if (fps.commanded) {
            fps.Pause(sc);
            ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] stop pitch=%d", search_pitch.getCurrentAngle());
        }
        auto completion = fps.completion;
        fps = FacePitchSearch{};
        fps.completion = completion;
        if (face_pitch_epoch.load() != motion_epoch_.load()) face_pitch_requested.store(false);
    } else if (search_blocked || gaze_moving || ps.running || search_cancel.load()) {
        fps.Pause(sc);
    } else {
        if (fps.Superseded(search_pitch)) {
            // A different owner (including stall protection) superseded this target.
            fps.commanded = false;
            face_pitch_requested.store(false);
            ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] cancelled: revision=%u current=%u", fps.revision, search_pitch.getCommandRevision());
        } else {
            int measured = 0;
            const auto limits = search_pitch.getAngleLimit();
            const int upper = std::min(static_cast<int>(limits.y), 600); // face search only: 60 degrees
            const int lower = std::clamp(100, limits.x, upper); // face search ends at 10 degrees
            const int goal = fps.upward ? upper : lower;
            bool segment_sample_valid = false;
            // Pitch has a 0.3125-degree hardware position quantum and can
            // settle slightly short of the requested endpoint. Reverse on
            // measured arrival within the pitch tolerance, not animation state.
            const bool valid_sample = fps.commanded && fps.Sample(search_pitch, now, measured, "pitch");
            const bool reached = valid_sample && search_arrived(measured, goal, kPitchArrivalTolerance);
            if (valid_sample && !reached && fps.Stalled(now) && !search_pitch.isTrackingCommandActive()) {
                fps.Stop(search_pitch, &measured);
                face_pitch_requested.store(false);
                ESP_LOGW("STAGE1", "[FACE_PITCH_SEARCH] aborted: stationary actual=%d target=%d", measured, goal);
            } else if (reached) {
                segment_sample_valid = true;
                fps.Stop(search_pitch, &measured);
                ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] segment complete actual=%d target=%d", measured, goal);
                if (fps.upward) {
                    fps.upward = false;
                } else {
                    face_pitch_requested.store(false);
                    ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] complete: no face; returning to body tracking pitch=%d target=%d", measured, lower);
                }
            }
            if (!fps.commanded && face_pitch_requested.load() &&
                Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
                int current = measured;
                const bool measured_ok = segment_sample_valid || search_pitch.tryGetCurrentAngle(current);
                if (measured_ok && fps.upward && current >= upper - kPitchArrivalTolerance) fps.upward = false;
                const int target = fps.upward ? upper : lower;
                if (lower < upper && measured_ok && AcquireFaceAxis(sc, now, kPitch)) {
                    // At both existing search bounds there is no safe outward
                    // allowance. Start from measured feedback and use the bound
                    // itself rather than moving outside the permitted range.
                    fps.Issue(search_pitch, target, now, kFacePitchSearchRate, &current);
                    ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] pitch=%d measured=%d target=%d tolerance=%d rate=%d", current, measured_ok, target, kPitchArrivalTolerance, kFacePitchSearchRate);
                } else if (lower >= upper) {
                    face_pitch_requested.store(false);
                    ESP_LOGI("STAGE1", "[FACE_PITCH_SEARCH] no available pitch range; returning to body tracking");
                }
            }
        }
    }
    if (search_blocked) {
        perception_looks.Invalidate();
        perception_yaw.Stop(search_yaw);
        perception_pitch.Stop(search_pitch);
    }
    if (!gaze_moving) {
        PerceptionLook look;
        const bool motion_available = !search_blocked && !ps.running && !search_cancel.load() && !face_pitch_requested.load();
        const auto result = perception_looks.Take(GetHAL().millis(), motion_available, look);
        if (result == PerceptionMailbox::Result::Expired) {
            ESP_LOGW("STAGE1", "perception look expired while motion was busy");
        } else if (result == PerceptionMailbox::Result::Ready) {
            auto& motion = sc.motion();
            auto& yaw = motion.yawServo();
            auto& pitch = motion.pitchServo();
            const int yaw_delta = look.yaw;
            const int pitch_delta = look.pitch;
            const bool face = look.face;
            const auto correct = [&](motion::Servo& servo, OwnedTracking& owned, int delta, const char* axis) {
                if (look.generation != Generation() || !IsPerceptionFresh(GetHAL().millis(), look.captured, look.max_age_ms)) return;
                if (delta == 0) {
                    owned.Stop(servo);
                    return;
                }
                int actual = 0;
                if (!servo.tryGetCurrentAngle(actual)) {
                    ESP_LOGW("STAGE1", "[TRACK_CORRECTION] axis=%s skipped: no measured position", axis);
                    return;
                }
                if (look.generation != Generation() || !IsPerceptionFresh(GetHAL().millis(), look.captured, look.max_age_ms)) return;
                int image_angle = 0;
                const bool pose_ok = look.pose_us >= 0 &&
                    servo.tryGetAngleAt(static_cast<uint32_t>(look.pose_us/1000), image_angle);
                if (pose_ok) delta = motion::RemainingCorrection(delta, image_angle, actual);
                if (delta == 0) {
                    owned.Stop(servo, &actual);
                    RecordCorrection(&servo==&yaw,actual,actual,face,pose_ok,true,now);
                    return;
                }
                if (!AcquireFaceAxis(sc, now, &servo == &yaw ? kYaw : kPitch)) return;
                if (look.generation != Generation() || !IsPerceptionFresh(GetHAL().millis(), look.captured, look.max_age_ms)) return;
                const auto limits = servo.getAngleLimit();
                const int target = std::clamp(actual + delta, limits.x, limits.y);
                if (&servo == &yaw && target != actual)
                    last_yaw_direction.store(target < actual ? -1 : 1);
                const int rate = face ? kFaceTrackingRate : kPerceptionRate;
                owned.Issue(servo, target, now, rate, &actual);
                RecordCorrection(&servo==&yaw,actual,target,face,pose_ok,false,now);
            };
            correct(yaw, perception_yaw, yaw_delta, "yaw");
            correct(pitch, perception_pitch, pitch_delta, "pitch");
        }
    }
    ServiceFaceEvent(sc, now);
}
} // namespace stackchan::stage1
