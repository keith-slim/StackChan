#include "voice_client.h"
#include "quiet_mode.h"
#include "../event_timer.h"
#include <application.h>
#include <esp_log.h>
#include <esp_random.h>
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
class SpeechManager {
public:
    bool Request(const Settings& config, const char* kind, const char* text, bool manual = false);
    bool IsBusy();
    uint8_t SleepSoundPlaying();
    void Cancel();
    void Reset();
    void SceneChanged(Phase phase, uint32_t now);
    void QueueScene(Kind kind);
    Activity CurrentActivity();
    void TickScene(const Settings& config, Phase phase, uint32_t now);
    void SelectFollowup(uint32_t now);
    void CancelFollowup(const char* reason = "interrupted");
    bool FollowupActive();
    bool TickFollowup(uint32_t now, bool allowed, bool parent_can_start, bool caption_visible);
    bool RequestFollowup(const Settings& config, const char* text);
    void EnterNap(const Settings& config, uint32_t now);
    void LeaveNap();
    void Quiet();
    void ResumeNap(const Settings& config, uint32_t now);
    bool SleepActive();
    Kind FinishSleep(const Settings& config, uint32_t now);
    bool Due(Kind kind, uint32_t now);
    void DiscardDueSleep(const Settings& config, uint32_t now);
    bool RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now);
    bool TickMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now);
private:
    bool RequestTracked(const Settings& config, const char* kind, const char* text, bool manual,
                        SpeechEventReceipt* receipt, bool log_rejection = true);
    void RearmMonologue(const Settings& config, uint32_t now);
    void Rearm(const Settings& config, Kind kind, uint32_t now);
    Kind pending_scene = Kind::None;
    Kind active_sleep = Kind::None;
    SpeechEventReceipt active_sleep_receipt;
    EventFollowup followup;
    Phase scene_phase = Phase::Boot;
    uint32_t scene_since = 0, next_snore_at = 0, next_talk_at = 0;
    uint32_t next_monologue_at = 0;
    uint16_t monologue_min = 0, monologue_max = 0;
    bool monologue_enabled = false;
    bool monologue_paused = false;
    uint32_t monologue_remaining = 0;
};
SpeechManager speech_manager;

void SpeechManager::RearmMonologue(const Settings& config, uint32_t now) {
    const uint32_t delay = MonologueDelay(config);
    next_monologue_at = event_timer::Next(now, delay);
    ESP_LOGI(TAG, "[SPEECH] kind=monologue phase=scheduled delay_minutes=%u",
             static_cast<unsigned>(delay / 60000U));
}
void SpeechManager::Rearm(const Settings& config, Kind kind, uint32_t now) {
    if (kind == Kind::Snore)
        next_snore_at = event_timer::Next(now, Delay(config.snore_min, config.snore_max));
    else if (kind == Kind::SleepTalk)
        next_talk_at = event_timer::Next(now, Delay(config.talk_min, config.talk_max));
}

bool SpeechManager::IsBusy() {
    return Application::GetInstance().IsAnnouncementActive();
}
uint8_t SpeechManager::SleepSoundPlaying() {
    return Application::GetInstance().ActiveSleepAnnouncement();
}
void SpeechManager::Cancel() {
    // Only snore/sleep-talk can be canceled. Leave greetings and conversation.
    Application::GetInstance().CancelSleepAnnouncement();
}
bool SpeechManager::RequestTracked(const Settings& config, const char* kind, const char* text, bool manual,
                           SpeechEventReceipt* receipt, bool log_rejection) {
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
    const bool queued = Application::GetInstance().RequestAnnouncement(kind, text, manual, receipt);
    // A weather event has its own accepted phrase log at the caller.
    // Busy retries are not utterances; avoid filling the log with them.
    if (std::strcmp(kind, "weather_change") != 0 && (queued || log_rejection))
        ESP_LOGI(TAG, "[SPEECH] kind=%s phase=%s trigger=%s transport=ws12800",
                 kind, queued ? "requested" : "busy_or_unavailable", manual ? "manual" : "automatic");
    return queued;
}
bool SpeechManager::Request(const Settings& config, const char* kind, const char* text, bool manual) {
    return RequestTracked(config, kind, text, manual, nullptr);
}
Activity SpeechManager::CurrentActivity() {
    return {IsBusy(), pending_scene != Kind::None, followup.Active()};
}
void SpeechManager::SelectFollowup(uint32_t now) { followup.Select(now); }
bool SpeechManager::FollowupActive() { return followup.Active(); }
void SpeechManager::CancelFollowup(const char* reason) {
    if (followup.Clear())
        ESP_LOGI(TAG, "[SPEECH] kind=dream_remark phase=skipped_dependency reason=%s", reason);
}
bool SpeechManager::TickFollowup(uint32_t now, bool allowed, bool parent_can_start, bool caption_visible) {
    auto& app = Application::GetInstance();
    const auto decision = followup.Poll(now, allowed, parent_can_start, IsBusy(),
                                      app.GetDeviceState() == kDeviceStateIdle, caption_visible);
    if (decision.ended)
        ESP_LOGI(TAG, "[SPEECH] kind=dream_remark phase=skipped_dependency reason=%s", decision.ended);
    return decision.ready;
}
bool SpeechManager::RequestFollowup(const Settings& config, const char* text) {
    if (!followup.Active() || !RequestTracked(config, "dream_remark", text, false, nullptr, false))
        return false;
    // The child now owns its own speech lifecycle. Do not retain the parent's
    // dependency lease while the child is queued or playing.
    followup.Clear();
    return true;
}
void SpeechManager::Reset() {
    CancelFollowup("reset");
    active_sleep_receipt.reset();
    pending_scene = active_sleep = Kind::None;
    scene_phase = Phase::Boot;
    scene_since = next_snore_at = next_talk_at = 0;
    next_monologue_at = 0;
    monologue_min = monologue_max = 0;
    monologue_enabled = false;
    monologue_paused = false;
    monologue_remaining = 0;
}
void SpeechManager::SceneChanged(Phase phase, uint32_t now) {
    pending_scene = Kind::None;
    scene_phase = phase;
    scene_since = now;
}
void SpeechManager::QueueScene(Kind kind) {
    pending_scene = kind;
}
void SpeechManager::TickScene(const Settings& config, Phase phase, uint32_t now) {
    if (pending_scene == Kind::None || scene_phase != phase) return;
    const char* phrase = Phrase(config, pending_scene);
    SpeechEventReceipt receipt;
    const bool linked = pending_scene == Kind::Timer && followup.NeedsParent();
    if (phrase && !IsBusy() && RequestTracked(config, Tag(pending_scene), phrase, false,
                                               linked ? &receipt : nullptr, false)) {
        if (linked) followup.Attach(std::move(receipt));
        pending_scene = Kind::None;
        return;
    }
    if (static_cast<uint32_t>(now - scene_since) > EventFollowup::kParentAdmissionMs) {
        ESP_LOGW(TAG, "[SPEECH] kind=%s phase=timed_out_waiting_for_idle", Tag(pending_scene));
        pending_scene = Kind::None;
        if (linked) CancelFollowup("parent_not_started");
    }
}
void SpeechManager::EnterNap(const Settings& config, uint32_t now) {
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    next_snore_at = next_talk_at = 0;
    Rearm(config, Kind::Snore, now);
    Rearm(config, Kind::SleepTalk, now);
}
void SpeechManager::LeaveNap() {
    Cancel();
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    next_snore_at = next_talk_at = 0;
}
void SpeechManager::Quiet() {
    // Morning, bedtime and explicit touch greetings are not background speech.
    if (pending_scene == Kind::Timer) pending_scene = Kind::None;
    next_snore_at = next_talk_at = 0;
    if (active_sleep != Kind::None) Cancel();
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    CancelFollowup("quiet");
}
void SpeechManager::ResumeNap(const Settings& config, uint32_t now) {
    if (next_snore_at == 0 && next_talk_at == 0 && active_sleep == Kind::None)
        EnterNap(config, now);
}
bool SpeechManager::SleepActive() { return active_sleep != Kind::None; }
Kind SpeechManager::FinishSleep(const Settings& config, uint32_t now) {
    if (active_sleep == Kind::None || SpeechResult(active_sleep_receipt) == SpeechEventResult::Pending)
        return Kind::None;
    const Kind completed = active_sleep;
    Rearm(config, completed, now);
    active_sleep = Kind::None;
    active_sleep_receipt.reset();
    return completed; // All terminal outcomes rearm this exact event's interval.
}
bool SpeechManager::Due(Kind kind, uint32_t now) {
    const uint32_t due = kind == Kind::Snore ? next_snore_at :
                         kind == Kind::SleepTalk ? next_talk_at : 0;
    return event_timer::Due(due, now);
}
void SpeechManager::DiscardDueSleep(const Settings& config, uint32_t now) {
    for (const auto kind : {Kind::Snore, Kind::SleepTalk}) {
        if (!Due(kind, now)) continue;
        Rearm(config, kind, now);
        ESP_LOGI(TAG, "[SPEECH] kind=%s phase=skipped_overlap", Tag(kind));
    }
}
bool SpeechManager::RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now) {
    if (kind != Kind::Snore && kind != Kind::SleepTalk) return false;
    SpeechEventReceipt receipt;
    if (RequestTracked(config, Tag(kind), text, false, &receipt)) {
        active_sleep = kind;
        active_sleep_receipt = std::move(receipt);
        if (kind == Kind::Snore) next_snore_at = 0;
        else next_talk_at = 0;
        return true;
    }
    Rearm(config, kind, now);
    return false;
}

bool SpeechManager::TickMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now) {
    // Web changes take effect without a reboot and start a fresh interval.
    if (monologue_enabled != config.monologue_enabled ||
        monologue_min != config.monologue_min || monologue_max != config.monologue_max) {
        monologue_enabled = config.monologue_enabled;
        monologue_min = config.monologue_min;
        monologue_max = config.monologue_max;
        next_monologue_at = 0;
        monologue_paused = false;
        monologue_remaining = 0;
    }
    // 小芝居と同じく、睡眠に入ったら期限を破棄し、起床後に新しい間隔を設定する。
    const bool timer_active = phase == Phase::Awake || phase == Phase::Theatre;
    if (!timer_active || !config.monologue_enabled || !config.monologue_prompt[0]) {
        next_monologue_at = 0;
        monologue_paused = false;
        monologue_remaining = 0;
        return false;
    }
    if (quiet_mode::Active()) {
        if (!monologue_paused) {
            monologue_remaining = next_monologue_at && static_cast<int32_t>(next_monologue_at - now) > 0
                ? next_monologue_at - now : (next_monologue_at ? 1U : MonologueDelay(config));
            monologue_paused = true;
        }
        return false;
    }
    if (monologue_paused) {
        next_monologue_at = event_timer::Next(now, monologue_remaining);
        monologue_paused = false;
    }
    const bool available = phase == Phase::Awake && eligible;
    if (!next_monologue_at) {
        if (available) RearmMonologue(config, now);
        return false;
    }
    if (!event_timer::Due(next_monologue_at, now)) return false;
    if (!available) {
        ESP_LOGI(TAG, "[SPEECH] kind=monologue phase=skipped_overlap");
        RearmMonologue(config, now);
        return false;
    }

    // Awake/idle is checked again by Application::RequestAnnouncement.
    const bool accepted = Request(config, "monologue", config.monologue_prompt);
    RearmMonologue(config, now); // A busy/error event never spins or retries immediately.
    return accepted;
}
} // namespace

bool Request(const Settings& config, const char* kind, const char* text, bool manual) { return speech_manager.Request(config, kind, text, manual); }
bool IsBusy() { return speech_manager.IsBusy(); }
uint8_t SleepSoundPlaying() { return speech_manager.SleepSoundPlaying(); }
void Cancel() { speech_manager.Cancel(); }
void Reset() { speech_manager.Reset(); }
void SceneChanged(Phase phase, uint32_t now) { speech_manager.SceneChanged(phase, now); }
void QueueScene(Kind kind) { speech_manager.QueueScene(kind); }
Activity CurrentActivity() { return speech_manager.CurrentActivity(); }
void TickScene(const Settings& config, Phase phase, uint32_t now) { speech_manager.TickScene(config, phase, now); }
void SelectFollowup(uint32_t now) { speech_manager.SelectFollowup(now); }
void CancelFollowup(const char* reason) { speech_manager.CancelFollowup(reason); }
bool FollowupActive() { return speech_manager.FollowupActive(); }
bool TickFollowup(uint32_t now, bool allowed, bool parent_can_start, bool caption_visible) { return speech_manager.TickFollowup(now, allowed, parent_can_start, caption_visible); }
bool RequestFollowup(const Settings& config, const char* text) { return speech_manager.RequestFollowup(config, text); }
void EnterNap(const Settings& config, uint32_t now) { speech_manager.EnterNap(config, now); }
void LeaveNap() { speech_manager.LeaveNap(); }
void Quiet() { speech_manager.Quiet(); }
void ResumeNap(const Settings& config, uint32_t now) { speech_manager.ResumeNap(config, now); }
bool SleepActive() { return speech_manager.SleepActive(); }
Kind FinishSleep(const Settings& config, uint32_t now) { return speech_manager.FinishSleep(config, now); }
bool Due(Kind kind, uint32_t now) { return speech_manager.Due(kind, now); }
void DiscardDueSleep(const Settings& config, uint32_t now) { speech_manager.DiscardDueSleep(config, now); }
bool RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now) { return speech_manager.RequestSleep(kind, config, text, now); }
bool TickMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now) { return speech_manager.TickMonologue(config, phase, eligible, now); }
} // namespace stackchan::stage1::voice
