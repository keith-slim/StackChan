#pragma once
// Stage-1 face / neck / lighting sequencer. All rendering and servo writes run
// under the existing LVGL lock through StackChan::update(). No new task.
#include <cstdint>
#include "stage1_clock.h"
#include "speech_face_policy.h"
#include "person_search_policy.h"
#include "../avatar/avatar/elements/emotion.h"

namespace stackchan {
class StackChan;
namespace stage1 {
// S3 facial states are separate from the 13-expression swipe UI, which is
// intentionally NOT ported. Calls changing LVGL objects hold the display lock.
enum class ConversationPose : uint8_t { None, Listening, Thinking };
void SetConversationPose(StackChan& stackchan, ConversationPose pose);
void BeginListeningComplete(StackChan& stackchan);
// Normal conversational speech only; all calls hold the existing display lock.
void PrepareSpeechExpression(StackChan& stackchan, const char* source);
void BeginSpeechTurn(StackChan& stackchan);
void StartSpeechEffects(StackChan& stackchan, avatar::Emotion emotion);
void UpdateSpeechEffects(StackChan& stackchan, avatar::Emotion emotion);
void EndSpeechEffects(StackChan& stackchan);
bool IsConversationFaceActive();
// Normal speech/listening presentation shares the same visual ledger.
// Caller holds the existing LVGL lock; scene-owned visuals are delegated.
bool AcquireDisplayFace(FaceLeaseOwner who = FaceLeaseOwner::Display);
bool DisplayFaceOwned();
bool DisplayFaceHeldBy(FaceLeaseOwner who);
void ReleaseDisplayFace(FaceLeaseOwner who = FaceLeaseOwner::Display);
void ReleaseAllDisplayFace(); // Stop/low-battery teardown only.
// Mouth arbitration: the single surface allowed to write the mouth now.
MouthSurface CurrentMouthSurface(bool pcm_fresh, bool pcm_was_fresh, bool modify_locked = false);
Config GetConfig(); // Call under LVGL lock after Start().
bool SetConfig(const Config& config); // Persist to NVS and apply; caller holds LVGL lock.
void Start();               // Called only after the Xiaozhi avatar is created.
void Stop();                // Before its LVGL screen is destroyed; caller owns LVGL lock.
void OnStandby(bool idle);  // Status change; does not touch UI objects.
void NotifyExternalSpeech(); // Caller holds LVGL lock: protect newer subtitles.
// Input handlers only enqueue a wake intent; LVGL and servo work stays
// serialized in Update(). true means that the sleep-touch was consumed.
bool RequestWakeTouch(const char* source = "unknown"); // Screen click or head pad press.
bool RequestWakeWord();     // Xiaozhi voice activation/connection.
bool IsWakeSequenceActive(); // Do not let a status/emotion reset erase its face.
bool IsSleepWakeEligible(); // Read-only sleep phase flag for head-pad debounce.
bool IsNapSleepActive(); // Under LVGL lock: preserve nap on background audio error.
bool IsNightBedtimeMessageActive(); // Bedtime TTS's trailing neutral must not abort the sleep sequence.
bool IsSleepSceneActive(); // Under LVGL lock: shared nap/night preparation and sleep.
void CancelForExternalChange(StackChan& stackchan, const char* source = "unknown"); // Under LVGL lock.
void NotifyManualMotion();  // External commands take ownership of the neck.
void NotifyManualLed();     // External commands take ownership of the LEDs.
bool IsAutonomousSceneActive();
bool CanRunRgbTest(); // existing Web test admission and resume policy; under LVGL lock
bool IsIdleServoMotionBlocked(); // Under LVGL lock: active scenes + first 3s of each skit.
bool RequestCue(const char* id); // Validated named action; future Live integration.
bool RequestSleep(); // Queue manual sleep until active speech/conversation drains.
bool RequestVoiceTest(const char* kind, const char* text); // Caller holds LVGL lock; wakes first during sleep.
// Queue a bounded relative neck correction from Xavier perception. The actual
// servo write is serialized by Update() under the existing LVGL/motion lock.
void RequestWakeSearchPitch(); // Queue absolute 10-degree pitch once per wake.
void StartPersonSearch(int yaw_delta);
void ResumePersonSearch(SearchSide side);
void StopPersonSearch();
void StartFacePitchSearch();
void StopFacePitchSearch();
bool IsFacePitchSearchRequested();
bool IsPersonSearchActive();
bool IsPersonSearchStopping();
bool IsSpeechTrackingPaused(); // Lock-free for perception worker.
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking = false);  // 0.1-degree units.
uint32_t PerceptionGeneration();
void InvalidatePerception();
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking,
                           uint32_t captured, uint32_t generation);
bool RequestPerceptionLook(int yaw_delta, int pitch_delta, bool face_tracking,
                           uint32_t captured, uint32_t generation, uint32_t max_age_ms,
                           int64_t pose_us = -1);
void Update(StackChan& stackchan);
} // namespace stage1
} // namespace stackchan
