#pragma once
#include "../../port_stage1/voice_client.h"
#include "../../events/speech/speech_event_base.h"

namespace stackchan::stage1::voice {
class SpeechController {
public:
    bool BindLifecycle(LifecycleManager& manager);
    bool Request(const Settings& config, const char* kind, const char* text, bool manual = false);
    bool RequestWithReceipt(const Settings& config, const char* kind, const char* text, SpeechEventReceipt& receipt, bool manual = false, events::Token token = {}) { return RequestTracked(config, kind, text, manual, &receipt, true, token); }
    bool RequestDrowsyReply(const Settings& config, uint32_t now, events::Token parent);
    bool IsBusy();
    uint8_t SleepSoundPlaying();
    void Cancel();
    void Reset();
    void SceneChanged(Phase phase, uint32_t now);
    void QueueScene(Kind kind, events::Token parent = {});
    Activity CurrentActivity();
    events::Result SceneSpeechResult() const;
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
    Kind FinishSleep(const Settings& config, uint32_t now, SpeechEventResult* outcome = nullptr, SpeechEventReceipt* finished_receipt = nullptr);
    bool Due(Kind kind, uint32_t now);
    void DiscardDueSleep(const Settings& config, uint32_t now);
    bool RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now, events::Token parent = {});
    bool PollMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now);
    bool RequestDueMonologue(const Settings& config, uint32_t now, SpeechEventReceipt* receipt = nullptr, events::Token token = {});
private:
    bool RequestManaged(SpeechEventBase& event, const Settings& config, const char* kind,
                        const char* text, bool manual, uint32_t now,
                        SpeechEventReceipt* receipt = nullptr, bool log_rejection = true,
                        events::Token parent = {}, events::Token* accepted_token = nullptr,
                        events::Dependency dependency = events::Dependency::AfterSuccess);
    LifecycleManager* lifecycle_ = nullptr;
    GreetingEvent greeting_;
    SleepTalkEvent sleep_talk_;
    SnoreEvent snore_;
    DreamRemarkEvent dream_remark_;
    DrowsyReplyEvent drowsy_reply_;
    events::Token drowsy_reply_token_;
    VoiceTestEvent voice_test_;
    bool RequestTracked(const Settings& config, const char* kind, const char* text, bool manual,
                        SpeechEventReceipt* receipt, bool log_rejection = true, events::Token token = {});
    void RearmMonologue(const Settings& config, uint32_t now);
    void Rearm(const Settings& config, Kind kind, uint32_t now);
    Kind pending_scene = Kind::None;
    events::Token pending_scene_parent;
    events::Token scene_greeting_token;
    events::Result scene_admission_result = events::Result::Completed;
    Kind active_sleep = Kind::None;
    SpeechEventReceipt active_sleep_receipt;
    EventFollowup followup;
    Phase scene_phase = Phase::Boot;
    uint32_t scene_since = 0;
    events::EventScheduler::Deadline next_snore_at, next_talk_at;
    events::EventScheduler::PausableInterval monologue_interval;
    uint16_t monologue_min = 0, monologue_max = 0;
    bool monologue_enabled = false;
};
} // namespace stackchan::stage1::voice
