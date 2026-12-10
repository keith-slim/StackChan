#include "voice_client.h"
#include "../controllers/speech/speech_controller.h"

namespace stackchan::stage1::voice {
namespace { SpeechController speech_manager; }
bool BindLifecycle(events::EventManager<events::kEventCapacity>& manager) { return speech_manager.BindLifecycle(manager); }
bool Request(const Settings& config, const char* kind, const char* text, bool manual) { return speech_manager.Request(config, kind, text, manual); }
bool RequestWithReceipt(const Settings& config, const char* kind, const char* text, SpeechEventReceipt& receipt, bool manual, events::Token token) { return speech_manager.RequestWithReceipt(config, kind, text, receipt, manual, token); }
bool RequestDrowsyReply(const Settings& config, uint32_t now, events::Token parent) { return speech_manager.RequestDrowsyReply(config, now, parent); }
bool IsBusy() { return speech_manager.IsBusy(); }
uint8_t SleepSoundPlaying() { return speech_manager.SleepSoundPlaying(); }
void Cancel() { speech_manager.Cancel(); }
void Reset() { speech_manager.Reset(); }
void SceneChanged(Phase phase, uint32_t now) { speech_manager.SceneChanged(phase, now); }
void QueueScene(Kind kind, events::Token parent) { speech_manager.QueueScene(kind, parent); }
Activity CurrentActivity() { return speech_manager.CurrentActivity(); }
events::Result SceneSpeechResult() { return speech_manager.SceneSpeechResult(); }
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
Kind FinishSleep(const Settings& config, uint32_t now, SpeechEventResult* outcome, SpeechEventReceipt* finished_receipt) { return speech_manager.FinishSleep(config, now, outcome, finished_receipt); }
bool Due(Kind kind, uint32_t now) { return speech_manager.Due(kind, now); }
void DiscardDueSleep(const Settings& config, uint32_t now) { speech_manager.DiscardDueSleep(config, now); }
bool RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now, events::Token parent) { return speech_manager.RequestSleep(kind, config, text, now, parent); }
bool PollMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now) { return speech_manager.PollMonologue(config, phase, eligible, now); }
bool RequestDueMonologue(const Settings& config, uint32_t now, SpeechEventReceipt* receipt, events::Token token) { return speech_manager.RequestDueMonologue(config, now, receipt, token); }
} // namespace stackchan::stage1::voice
