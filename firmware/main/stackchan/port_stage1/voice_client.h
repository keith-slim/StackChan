#pragma once
// Shared Stage-1 speech scheduling and lifecycle, using Xiaozhi's existing
// announcement transport. Scene/dream decisions remain in port_stage1.
#include "voice_settings.h"
#include "stage1_clock.h"
#include "event_followup.h"
#include <cstdint>

#include "../events/core/event_manager.h"
namespace stackchan::stage1::voice {
enum class Kind : uint8_t {
    None, Bedtime, Morning, Touch, Timer, Snore, SleepTalk
};
bool BindLifecycle(events::EventManager<events::kEventCapacity>& manager);
bool Request(const Settings& config, const char* kind, const char* text, bool manual = false);
bool RequestWithReceipt(const Settings& config, const char* kind, const char* text,
                        SpeechEventReceipt& receipt, bool manual = false, events::Token token = {});
bool RequestDrowsyReply(const Settings& config, uint32_t now, events::Token parent);
bool IsBusy(); // Queued/generating/playing voice; used for scene ordering.
uint8_t SleepSoundPlaying(); // 0=none, 1=snore, 2=sleep talk; actual playback.
void Cancel(); // Invalidate a stale nap voice, not a greeting or conversation.

// All methods below are called by the Stage-1 update under its LVGL lock.
void Reset();
void SceneChanged(Phase phase, uint32_t now);
void QueueScene(Kind kind, events::Token parent = {});
Activity CurrentActivity();
events::Result SceneSpeechResult();
void TickScene(const Settings& config, Phase phase, uint32_t now);
void SelectFollowup(uint32_t now);
void CancelFollowup(const char* reason = "interrupted");
bool FollowupActive();
bool TickFollowup(uint32_t now, bool allowed, bool parent_can_start, bool caption_visible);
bool RequestFollowup(const Settings& config, const char* text);
void EnterNap(const Settings& config, uint32_t now);
void LeaveNap();
void Quiet(); // Suppress autonomous voice; does not touch ordinary conversation.
void ResumeNap(const Settings& config, uint32_t now);
bool SleepActive();
Kind FinishSleep(const Settings& config, uint32_t now, SpeechEventResult* outcome = nullptr, SpeechEventReceipt* finished_receipt = nullptr); // Exact event receipt, not global idle.
bool Due(Kind kind, uint32_t now);
void DiscardDueSleep(const Settings& config, uint32_t now);
bool RequestSleep(Kind kind, const Settings& config, const char* text, uint32_t now, events::Token parent = {});
// S3-style automatic monologue scheduler. It reuses the Stage-1 update task,
// so no additional FreeRTOS task stack is allocated.
bool PollMonologue(const Settings& config, Phase phase, bool eligible, uint32_t now);
bool RequestDueMonologue(const Settings& config, uint32_t now, SpeechEventReceipt* receipt = nullptr, events::Token token = {});
}
