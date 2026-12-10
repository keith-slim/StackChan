#include "speech_controller.h"
#include "../../port_stage1/quiet_mode.h"
#include "../../event_timer.h"
#include <application.h>
#include <esp_log.h>
#include <esp_random.h>
#include <hal/hal.h>
#include <cstring>
#include <initializer_list>

namespace stackchan::stage1::voice {
namespace {
constexpr char TAG[] = "STAGE1-VOICE";
const char* Tag(Kind kind) {
    switch (kind) {
    case Kind::Bedtime: return "bedtime";
    case Kind::Morning: return "morning";
    case Kind::Touch: return "touch";
    case Kind::Timer: return "timer";
    case Kind::Snore: return "snore";
    case Kind::SleepTalk: return "sleep_talk";
    default: return "unknown";
    }
}
const char* Phrase(const Settings& config, Kind kind) {
    switch (kind) {
    case Kind::Bedtime: return config.bedtime;
    case Kind::Morning: return config.morning;
    case Kind::Touch: return config.touch;
    case Kind::Timer: return config.timer;
    default: return nullptr;
    }
}
uint32_t Delay(uint16_t lo, uint16_t hi) {
    return (static_cast<uint32_t>(lo) + esp_random() % (static_cast<uint32_t>(hi - lo) + 1)) * 1000;
}
uint32_t MonologueDelay(const Settings& config) {
    const uint32_t minutes = static_cast<uint32_t>(config.monologue_min) +
        esp_random() % (static_cast<uint32_t>(config.monologue_max - config.monologue_min) + 1);
    return minutes * 60U * 1000U;
}
// Fixed instance: all mutable scheduler state belongs to this manager.
// Existing external API remains a facade; no extra task or heap allocation.
} // namespace

void SpeechController::RearmMonologue(const Settings& config, uint32_t now) {
    const uint32_t delay = MonologueDelay(config);
    monologue_interval.Arm(now, delay);
}
void SpeechController::Rearm(const Settings& config, Kind kind, uint32_t now) {
    if (kind == Kind::Snore)
        next_snore_at.Arm(now, Delay(config.snore_min, config.snore_max));
    else if (kind == Kind::SleepTalk)
        next_talk_at.Arm(now, Delay(config.talk_min, config.talk_max));
}

bool SpeechController::IsBusy() {
    return Application::GetInstance().IsAnnouncementActive();
}
uint8_t SpeechController::SleepSoundPlaying() {
    return Application::GetInstance().ActiveSleepAnnouncement();
}
void SpeechController::Cancel() {
    // Only snore/sleep-talk can be canceled. Leave greetings and conversation.
    Application::GetInstance().CancelSleepAnnouncement();
}
bool SpeechController::RequestTracked(const Settings& config, const char* kind, const char* text, bool manual,
                           SpeechEventReceipt* receipt, bool log_rejection, events::Token token) {
    (void)config;
    if (receipt) receipt->reset();
    if (!kind || !text || !text[0] || std::strlen(text) > 512) return false;
    // Only autonomous announcements are silenced. Touch/wake-word and
    // explicitly requested speech must continue to work in quiet mode.
    const bool autonomous = std::strcmp(kind, "snore") == 0 ||
                            std::strcmp(kind, "sleep_talk") == 0 ||
                            std::strcmp(kind, "dream_remark") == 0 ||
                            std::strcmp(kind, "monologue") == 0 ||
                            std::strcmp(kind, "weather_change") == 0 ||
                            std::strcmp(kind, "conversation_remark") == 0 ||
                            std::strcmp(kind, "drowsy_reply") == 0 ||
                            std::strcmp(kind, "timer") == 0;
    if (!manual && autonomous && quiet_mode::Active()) {
        if (log_rejection) ESP_LOGI(TAG, "[SPEECH] kind=%s phase=suppressed_quiet", kind);
        return false;
    }
    const bool queued = Application::GetInstance().RequestAnnouncement(kind, text, manual, receipt, {token.type, token.generation, false});
    // A weather event has its own accepted phrase log at the caller.
    // Busy retries are not utterances; avoid filling the log with them.
    if (std::strcmp(kind, "weather_change") != 0 && (queued || log_rejection))
        ESP_LOGI(TAG, "[SPEECH] kind=%s phase=%s managed_id=%lu trigger=%s transport=ws12800",
                 kind, queued ? "requested" : "busy_or_unavailable",
                 static_cast<unsigned long>(token.generation), manual ? "manual" : "automatic");
    return queued;
}
bool SpeechController::BindLifecycle(LifecycleManager& manager) {
    if (lifecycle_) return lifecycle_ == &manager;
    if (!(manager.Register(greeting_) && manager.Register(sleep_talk_) &&
          manager.Register(snore_) && manager.Register(dream_remark_) &&
          manager.Register(drowsy_reply_) && manager.Register(voice_test_))) return false;
    lifecycle_ = &manager;
    return true;
}
bool SpeechController::RequestManaged(SpeechEventBase& event, const Settings& config, const char* kind,
        const char* text, bool manual, uint32_t now, SpeechEventReceipt* receipt, bool log_rejection,
        events::Token parent, events::Token* accepted_token, events::Dependency dependency) {
    if (accepted_token) *accepted_token = {};
    if (!lifecycle_) return RequestTracked(config, kind, text, manual, receipt, log_rejection);
    // Callers of managed scene speech hold the Stage1/LVGL serialization lock.
    // A Web test can run between frames, so retire the previous exact receipt
    // before evaluating this immediate request.
    lifecycle_->Service(now);
    return event.Offer(*lifecycle_, now, [&](SpeechEventReceipt& tracked, events::Token token) {
        return RequestTracked(config, kind, text, manual, &tracked, log_rejection, token);
    }, receipt, parent, accepted_token, [](const SpeechEventReceipt& active) {
        return Application::GetInstance().CancelAnnouncement(active);
    }, dependency);
}
bool SpeechController::Request(const Settings& config, const char* kind, const char* text, bool manual) {
    if (kind && manual && (std::strcmp(kind, "test") == 0 || std::strcmp(kind, "monologue") == 0))
        return RequestManaged(voice_test_, config, kind, text, manual, GetHAL().millis());
    if (kind && std::strcmp(kind, "drowsy_reply") == 0)
        return RequestManaged(drowsy_reply_, config, kind, text, manual, GetHAL().millis());
    return RequestTracked(config, kind, text, manual, nullptr);
}
bool SpeechController::RequestDrowsyReply(const Settings& config, uint32_t now, events::Token parent) {
    if (!parent || !lifecycle_ || !lifecycle_->IsRunning(parent) || quiet_mode::Active()) return false;
    return RequestManaged(drowsy_reply_, config, "drowsy_reply", "……起きてるよ。",
                          false, now, nullptr, false, parent, &drowsy_reply_token_, events::Dependency::Concurrent);
}
Activity SpeechController::CurrentActivity() {
    // PCM/transport ownership may already be released on Application's task,
    // but the UI lifecycle has not necessarily observed the terminal receipt.
    const bool retiring_speech = lifecycle_ &&
        (lifecycle_->Status(events::Id(events::EventType::Greeting)) != events::State::Idle ||
         lifecycle_->Status(events::Id(events::EventType::DreamRemark)) != events::State::Idle);
    return {IsBusy() || retiring_speech, pending_scene != Kind::None, followup.Active()};
}
events::Result SpeechController::SceneSpeechResult() const {
    if (pending_scene != Kind::None) return events::Result::Running;
    if (scene_greeting_token && lifecycle_) return lifecycle_->LastResult(scene_greeting_token);
    return scene_admission_result;
}
void SpeechController::SelectFollowup(uint32_t now) { followup.Select(now); }
bool SpeechController::FollowupActive() { return followup.Active(); }
void SpeechController::CancelFollowup(const char* reason) {
    if (followup.Clear())
        ESP_LOGI(TAG, "[SPEECH] kind=dream_remark phase=skipped_dependency reason=%s", reason);
}
bool SpeechController::TickFollowup(uint32_t now, bool allowed, bool parent_can_start, bool caption_visible) {
    auto& app = Application::GetInstance();
    const auto decision = followup.Poll(now, allowed, parent_can_start, IsBusy(),
                                      app.GetDeviceState() == kDeviceStateIdle, caption_visible);
    if (decision.ended)
        ESP_LOGI(TAG, "[SPEECH] kind=dream_remark phase=skipped_dependency reason=%s", decision.ended);
    return decision.ready;
}
bool SpeechController::RequestFollowup(const Settings& config, const char* text) {
    if (!followup.Active() || !RequestManaged(dream_remark_, config, "dream_remark", text, false, GetHAL().millis(), nullptr, false, followup.ParentToken()))
        return false;
    // The child now owns its own speech lifecycle. Do not retain the parent's
    // dependency lease while the child is queued or playing.
    followup.Clear();
    return true;
}
void SpeechController::Reset() {
    if (lifecycle_ && drowsy_reply_token_) lifecycle_->Cancel(drowsy_reply_token_, GetHAL().millis());
    drowsy_reply_token_ = {};
    CancelFollowup("reset");
    Application::GetInstance().DiscardSleepTranscript(active_sleep_receipt);
    active_sleep_receipt.reset();
    pending_scene = active_sleep = Kind::None;
    pending_scene_parent = {};
    scene_greeting_token = {};
    scene_admission_result = events::Result::Completed;
    scene_phase = Phase::Boot;
    scene_since = 0;
    next_snore_at.Clear(); next_talk_at.Clear();
    monologue_interval.Clear();
    monologue_min = monologue_max = 0;
    monologue_enabled = false;
}
void SpeechController::SceneChanged(Phase phase, uint32_t now) {
    if (phase != Phase::NapDrowsy && drowsy_reply_token_) {
        if (lifecycle_) lifecycle_->Cancel(drowsy_reply_token_, now);
        drowsy_reply_token_ = {};
    }
    pending_scene = Kind::None;
    pending_scene_parent = {};
    scene_greeting_token = {};
    scene_admission_result = events::Result::Completed;
    scene_phase = phase;
    scene_since = now;
}
void SpeechController::QueueScene(Kind kind, events::Token parent) {
    pending_scene = kind;
    pending_scene_parent = parent;
}
void SpeechController::TickScene(const Settings& config, Phase phase, uint32_t now) {
    if (pending_scene == Kind::None || scene_phase != phase) return;
    const char* phrase = Phrase(config, pending_scene);
    SpeechEventReceipt receipt;
    events::Token parent_token;
    const bool linked = pending_scene == Kind::Timer && followup.NeedsParent();
    const auto dependency = pending_scene_parent ? events::Dependency::Concurrent : events::Dependency::AfterSuccess;
    if (pending_scene_parent && lifecycle_ && !lifecycle_->IsRunning(pending_scene_parent)) {
        pending_scene = Kind::None;
        pending_scene_parent = {};
        if (linked) CancelFollowup("parent_not_started");
        return;
    }
    if (phrase && !IsBusy() && RequestManaged(greeting_, config, Tag(pending_scene), phrase, false, now,
                                               linked ? &receipt : nullptr, false, pending_scene_parent, &parent_token, dependency)) {
        scene_greeting_token = parent_token;
        if (linked) followup.Attach(std::move(receipt), parent_token);
        pending_scene = Kind::None;
        pending_scene_parent = {};
        return;
    }
    if (static_cast<uint32_t>(now - scene_since) > EventFollowup::kParentAdmissionMs) {
        ESP_LOGW(TAG, "[SPEECH] kind=%s phase=timed_out_waiting_for_idle", Tag(pending_scene));
        scene_admission_result = events::Result::TimedOut;
        pending_scene = Kind::None;
        pending_scene_parent = {};
        if (linked) CancelFollowup("parent_not_started");
    }
}
void SpeechController::EnterNap(const Settings& config, uint32_t now) {
    Application::GetInstance().DiscardSleepTranscript(active_sleep_receipt);
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    next_snore_at.Clear(); next_talk_at.Clear();
    Rearm(config, Kind::Snore, now);
    Rearm(config, Kind::SleepTalk, now);
}
void SpeechController::LeaveNap() {
    Application::GetInstance().DiscardSleepTranscript(active_sleep_receipt);
    Cancel();
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    next_snore_at.Clear(); next_talk_at.Clear();
}
void SpeechController::Quiet() {
    if (lifecycle_ && drowsy_reply_token_) lifecycle_->Cancel(drowsy_reply_token_, GetHAL().millis());
    drowsy_reply_token_ = {};
    // Morning, bedtime and explicit touch greetings are not background speech.
    if (pending_scene == Kind::Timer) { pending_scene = Kind::None; pending_scene_parent = {}; }
    next_snore_at.Clear(); next_talk_at.Clear();
    Application::GetInstance().DiscardSleepTranscript(active_sleep_receipt);
    if (active_sleep != Kind::None) Cancel();
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    CancelFollowup("quiet");
}
void SpeechController::ResumeNap(const Settings& config, uint32_t now) {
    if (!next_snore_at.Armed() && !next_talk_at.Armed() && active_sleep == Kind::None)
        EnterNap(config, now);
}
bool SpeechController::SleepActive() { return active_sleep != Kind::None; }
Kind SpeechController::FinishSleep(const Settings& config, uint32_t now, SpeechEventResult* outcome, SpeechEventReceipt* finished_receipt) {
    if (outcome) *outcome = SpeechEventResult::Pending;
    if (finished_receipt) finished_receipt->reset();
    if (active_sleep == Kind::None) return Kind::None;
    const auto result = SpeechResult(active_sleep_receipt);
    if (result == SpeechEventResult::Pending) return Kind::None;
    if (outcome) *outcome = result;
    const Kind completed = active_sleep;
    if (finished_receipt) *finished_receipt = active_sleep_receipt;
    else if (completed == Kind::SleepTalk) Application::GetInstance().DiscardSleepTranscript(active_sleep_receipt);
    Rearm(config, completed, now);
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    return completed; // All terminal outcomes rearm this exact event's interval.
}
bool SpeechController::Due(Kind kind, uint32_t now) {
    return kind == Kind::Snore ? next_snore_at.Due(now) :
           kind == Kind::SleepTalk ? next_talk_at.Due(now) : false;
}
void SpeechController::DiscardDueSleep(const Settings& config, uint32_t now) {
    for (const auto kind : {Kind::Snore, Kind::SleepTalk}) {
        if (!Due(kind, now)) continue;
        Rearm(config, kind, now);
    }
}
bool SpeechController::RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now, events::Token parent) {
    if (kind != Kind::Snore && kind != Kind::SleepTalk) return false;
    SpeechEventReceipt receipt;
    if (RequestManaged(kind == Kind::SleepTalk ? static_cast<SpeechEventBase&>(sleep_talk_) : static_cast<SpeechEventBase&>(snore_),
                       config, Tag(kind), text, false, now, &receipt, true, parent, nullptr,
                       parent ? events::Dependency::Concurrent : events::Dependency::AfterSuccess)) {
        active_sleep = kind;
        active_sleep_receipt = std::move(receipt);
        if (kind == Kind::Snore) next_snore_at.Clear();
        else next_talk_at.Clear();
        return true;
    }
    Rearm(config, kind, now);
    return false;
}

bool SpeechController::PollMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now) {
    // Web changes take effect without a reboot and start a fresh interval.
    if (monologue_enabled != config.monologue_enabled ||
        monologue_min != config.monologue_min || monologue_max != config.monologue_max) {
        monologue_enabled = config.monologue_enabled;
        monologue_min = config.monologue_min;
        monologue_max = config.monologue_max;
        monologue_interval.Clear();
    }
    // 小芝居と同じく、睡眠に入ったら期限を破棄し、起床後に新しい間隔を設定する。
    const bool timer_active = phase == Phase::Awake || phase == Phase::Theatre;
    if (!timer_active || !config.monologue_enabled || !config.monologue_prompt[0]) {
        monologue_interval.Clear();
        return false;
    }
    if (quiet_mode::Active()) {
        monologue_interval.Pause(now, [&] { return MonologueDelay(config); });
        return false;
    }
    monologue_interval.Resume(now);
    const bool available = phase == Phase::Awake && eligible;
    if (!monologue_interval.Armed()) {
        if (available) RearmMonologue(config, now);
        return false;
    }
    if (!monologue_interval.Due(now)) return false;
    if (!available) {
        RearmMonologue(config, now);
        return false;
    }

    return true;
}
bool SpeechController::RequestDueMonologue(const Settings& config, uint32_t now, SpeechEventReceipt* receipt, events::Token token) {
    // Awake/idle is checked again by Application::RequestAnnouncement.
    const bool accepted = RequestTracked(config, "monologue", config.monologue_prompt, false, receipt, true, token);
    RearmMonologue(config, now); // A busy/error event never spins or retries immediately.
    return accepted;
}
} // namespace stackchan::stage1::voice
