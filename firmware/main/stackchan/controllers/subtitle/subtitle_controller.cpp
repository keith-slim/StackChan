#include "subtitle_controller.h"
#include <stackchan/stackchan.h>
#include <stackchan/config/low_battery.h>
#include "../../events/core/controller_events.h"
#include "caption_presentation.h"
#include "subtitle_timing.h"
#include <new>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace stackchan::stage1 {
namespace { constexpr char TAG[] = "StackChanAvatarDisplay"; }
bool SubtitleController::PresentationPending()
{
    return !ManagedEvents().ResourcesAvailable(CaptionPresentation::kResource);
}
void SubtitleController::RecordTrace(TraceKind kind, uint32_t bytes, uint32_t played_ms, uint32_t target_ms)
{
    if (!trace_attempted_) {
        trace_attempted_ = true;
        void* storage = heap_caps_malloc(sizeof(TraceBuffer), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (storage) subtitle_trace_ = new (storage) TraceBuffer{};
    }
    if (!subtitle_trace_) return; // do not fall back to internal RAM
    auto& trace = *subtitle_trace_;
    if (trace.count < 32) trace.records[trace.count++] = {kind, bytes, played_ms, target_ms, lv_tick_get()};
    else ++trace.dropped;
}
void SubtitleController::FlushTrace(const char* reason)
{
    if (subtitle_trace_) {
        auto& trace = *subtitle_trace_;
        ESP_LOGI(TAG, "[SUBTITLE_DIAG] phase=summary reason=%s count=%lu dropped=%lu",
                 reason, static_cast<unsigned long>(trace.count), static_cast<unsigned long>(trace.dropped));
        for (uint32_t i = 0; i < trace.count; ++i) {
            const auto& r = trace.records[i];
            ESP_LOGI(TAG, "[SUBTITLE_DIAG] phase=%s bytes=%lu pcm_ms=%lu target_ms=%lu tick_ms=%lu",
                     r.kind == TraceKind::Receive ? "rx_dispatch" : "present_request",
                     static_cast<unsigned long>(r.bytes), static_cast<unsigned long>(r.played_ms),
                     static_cast<unsigned long>(r.target_ms), static_cast<unsigned long>(r.tick_ms));
        }
        subtitle_trace_->~TraceBuffer();
        heap_caps_free(subtitle_trace_);
        subtitle_trace_ = nullptr;
    }
    trace_attempted_ = false;
}
void SubtitleController::ResetSubtitleQueue()
{
    FlushTrace("reset");
    subtitle_queue_.clear();
    presentation_revision_ = 0;
    if (GetStackChan().hasAvatar()) GetStackChan().avatar().releaseUnusedSpeechPresentation();
    subtitle_memory_sampled_ = false;
    subtitle_displaying_ = false;
    subtitle_reviewing_ = false;
    subtitle_preview_shown_ = false;
    subtitle_playback_started_ = false;
    subtitle_pcm_sync_ = false;
    subtitle_playback_synced_ = false;
    subtitle_next_playback_ms_ = 0;
    subtitle_latest_playback_ms_ = 0;
    subtitle_prestart_queued_ = false;
    subtitle_until_ms_ = 0;
    subtitle_review_wait_until_ms_ = 0;
    if (subtitle_timer_ != nullptr) {
        lv_timer_delete(subtitle_timer_);
        subtitle_timer_ = nullptr;
    }
}

void SubtitleController::BeginSubtitleReview()
{
    // Review only unread captions; if all played live, keep the last one
    // visible for a reading interval before hiding the bubble.
    const bool has_unread = !subtitle_queue_.empty();
    if (!has_unread && !subtitle_playback_started_) {
        if (GetStackChan().hasAvatar()) GetStackChan().avatar().releaseUnusedSpeechPresentation();
        return;
    }
    if (!GetStackChan().hasAvatar()) return;
    auto& avatar = GetStackChan().avatar();
    if (presentation_revision_ && avatar.speechRevision() != presentation_revision_) {
        ResetSubtitleQueue();
        return;
    }
    if (!avatar.reserveSpeechPresentation()) return;
    presentation_revision_ = avatar.speechRevision();
    subtitle_reviewing_ = true;
    subtitle_displaying_ = !has_unread;
    const uint32_t now = lv_tick_get();
    // Give late network frames a short chance to arrive after audio ends.
    subtitle_review_wait_until_ms_ = now + 450;
    subtitle_until_ms_ = 0;
    if (!has_unread) {
        uint32_t duration = 1700;
        const auto& bubble = GetStackChan().avatar().getKeyElements().speechBubble;
        if (bubble) duration = bubble->getDisplayDurationMs();
        subtitle_until_ms_ = now + std::min<uint32_t>((duration * 3u) / 2u, 8000u);
    }
    if (subtitle_timer_ == nullptr) {
        subtitle_timer_ = lv_timer_create(
            [](lv_timer_t* timer) {
                auto* self = static_cast<SubtitleController*>(
                    lv_timer_get_user_data(timer));
                self->AdvanceSubtitle();
            }, 100, this);
        if (!subtitle_timer_) {
            // Allocation failure is terminal; do not keep the presentation
            // reserved forever, and never clear a later caption.
            avatar.clearSpeechIfCurrent(presentation_revision_);
            ResetSubtitleQueue();
            ESP_LOGW(TAG, "[SUBTITLE] review timer unavailable");
            return;
        }
    }
    ESP_LOGI(TAG, "[SUBTITLE] audio finished; review queued (%u parts)",
             static_cast<unsigned>(subtitle_queue_.size()));
}

void SubtitleController::AdvanceSubtitle()
{
    if (stackchan::low_battery::Active() || !subtitle_reviewing_) return;
    if (!GetStackChan().hasAvatar() ||
        GetStackChan().avatar().speechRevision() != presentation_revision_) {
        ResetSubtitleQueue();
        return;
    }
    const uint32_t now = lv_tick_get();
    if (static_cast<int32_t>(now - subtitle_review_wait_until_ms_) < 0) return;
    if (subtitle_displaying_ && static_cast<int32_t>(now - subtitle_until_ms_) < 0) return;

    if (subtitle_queue_.empty()) {
        subtitle_reviewing_ = false;
        subtitle_displaying_ = false;
        if (subtitle_timer_ != nullptr) {
            lv_timer_delete(subtitle_timer_);
            subtitle_timer_ = nullptr;
        }
        auto& avatar = GetStackChan().avatar();
        avatar.clearSpeechIfCurrent(presentation_revision_);
        avatar.releaseUnusedSpeechPresentation();
        presentation_revision_ = 0;
        ESP_LOGI(TAG, "[SUBTITLE] review completed; bubble hidden");
        return;
    }

    auto text = std::move(subtitle_queue_.front());
    subtitle_queue_.pop_front();
    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) {
        ResetSubtitleQueue();
        return;
    }
    stackchan.avatar().setSpeech(text.c_str());
    presentation_revision_ = stackchan.avatar().speechRevision();

    uint32_t duration = 1700;
    const auto& bubble = stackchan.avatar().getKeyElements().speechBubble;
    if (bubble) duration = bubble->getDisplayDurationMs();

    // The live preview changes immediately. Only post-speech review needs
    // enough time for the user to read each complete phrase.
    // 1.7 s -> 2.55 s, 2.6 s -> 3.9 s, 5.5 s -> 8.0 s maximum.
    duration = std::min<uint32_t>((duration * 3u) / 2u, 8000u);

    subtitle_until_ms_ = now + duration;
    subtitle_displaying_ = true;
    ESP_LOGI(TAG, "[SUBTITLE] review: %s (%lu ms; remaining %u)",
             text.c_str(), static_cast<unsigned long>(duration),
             static_cast<unsigned>(subtitle_queue_.size()));
}

void SubtitleController::AdvanceLiveSubtitle(uint32_t played_ms, bool at_phrase_boundary)
{
    if ((!subtitle_speaking_ && !subtitle_prestart_queued_) || subtitle_queue_.empty()) return;
    if (subtitle_playback_started_) {
        const uint32_t target = subtitle_next_playback_ms_ +
            (subtitle_pcm_sync_ || at_phrase_boundary ? 0u : 300u);
        if (!subtitle_timing::Due(played_ms, target)) return;
    }

    auto& avatar = GetStackChan().avatar();
    const auto previous_revision = avatar.speechRevision();
    avatar.setSpeech(subtitle_queue_.front().c_str());
    const auto current_revision = avatar.speechRevision();
    // Retain a prepared page if the existing presentation lease refused it.
    if (subtitle_pcm_sync_ && current_revision == previous_revision) return;
    auto text = std::move(subtitle_queue_.front());
    subtitle_queue_.pop_front();
    presentation_revision_ = current_revision;

    const bool first = !subtitle_playback_started_;
    subtitle_playback_started_ = true;
    subtitle_playback_synced_ = true;
    subtitle_preview_shown_ = true;

    if (subtitle_pcm_sync_) {
        const uint32_t target = first ? 0 : subtitle_next_playback_ms_;
        RecordTrace(TraceKind::Present, static_cast<uint32_t>(text.size()), played_ms, target);
        subtitle_next_playback_ms_ = subtitle_timing::NextGeneratedDeadline(
            target, std::string_view(text.data(), text.size()));
        return;
    }

    // Local cached replies and other legacy paths retain their timing.
    uint32_t duration = 0;
    for (unsigned char c : text) {
        if ((c & 0xC0) != 0x80) duration += c < 0x80 ? 60u : 175u;
    }
    duration = std::clamp<uint32_t>(duration, 700u, 7500u);

    // Anchor the first phrase to PCM time zero, not the late-arriving
    // subtitle. Advance subsequent deadlines on this same audio timeline.
    // Otherwise every display delay is added to all later subtitles.
    if (first) {
        subtitle_next_playback_ms_ = duration;
    } else {
        subtitle_next_playback_ms_ += duration;
    }
    ESP_LOGI(TAG,
             "[SUBTITLE] playback=%lu ms, next=%lu ms, via=%s%s, remaining=%u: %s",
             static_cast<unsigned long>(played_ms),
             static_cast<unsigned long>(subtitle_next_playback_ms_),
             first ? "first" : (at_phrase_boundary ? "pause" : "clock"),
             first && played_ms > 0 ? "(pcm-anchored)" : "",
             static_cast<unsigned>(subtitle_queue_.size()), text.c_str());
}

void SubtitleController::BeginPlayback()
{
    if (subtitle_prestart_queued_) {
        // Append already reset the old response and consumed its first
        // visible part. Preserve that revision, remaining pages and PCM-zero
        // deadline; resetting here would display the same answer twice.
        subtitle_prestart_queued_ = false;
        ESP_LOGI(TAG, "[SUBTITLE] preserved %u pre-start parts",
                 static_cast<unsigned>(subtitle_queue_.size()));
    } else {
        // No new pre-start text: only the old response's unread captions
        // can be present, so discard them on the new speech boundary.
        if (!subtitle_queue_.empty() || subtitle_reviewing_) {
            ESP_LOGI(TAG,
                     "[SUBTITLE] discard stale captions on new speech (%u parts)",
                     static_cast<unsigned>(subtitle_queue_.size()));
        }
        ResetSubtitleQueue();
    }
    subtitle_speaking_ = true;
    if (!subtitle_pcm_sync_ && !subtitle_playback_started_) AdvanceLiveSubtitle(0, false);
}
void SubtitleController::FinishPlayback()
{
    if (subtitle_speaking_) {
        subtitle_speaking_ = false;
        subtitle_preview_shown_ = false;
        FlushTrace("audio_finished");
        BeginSubtitleReview();
    }
}
void SubtitleController::ClearForLowBattery()
{
    ResetSubtitleQueue();
    subtitle_speaking_ = false;
    ClearHint();
}
void SubtitleController::OnProgress(const char* role, const char* content)
{
    if (!subtitle_speaking_) return;
    const bool pcm = strcmp(role, "assistant_pcm") == 0;
    if (!pcm && subtitle_pcm_sync_) return;
    const bool at_phrase_boundary = strcmp(role, "assistant_pause") == 0;
    char* end = nullptr;
    const auto played = std::strtoul(content, &end, 10);
    if (end == content || *end != '\0') return;
    const uint32_t played_ms = static_cast<uint32_t>(played);
    if (pcm) subtitle_pcm_sync_ = true;
    // Preserve the audio timeline for subsequent pages, even when text
    // arrives before the first PCM progress callback.
    subtitle_latest_playback_ms_ = played_ms;
    AdvanceLiveSubtitle(played_ms, at_phrase_boundary);
}
void SubtitleController::Append(const char* content, bool pcm_sync)
{
    auto& stackchan = GetStackChan();
    if (!subtitle_speaking_ && !subtitle_prestart_queued_) {
        // The first text packet of the upcoming response may arrive while
        // we are still LISTENING. Discard only the old response's review,
        // then retain all pre-start packets until SPEAKING begins.
        ESP_LOGI(TAG,
                 "[SUBTITLE] new response text before speaking; old review=%u parts",
                 static_cast<unsigned>(subtitle_queue_.size()));
        ResetSubtitleQueue();
        subtitle_prestart_queued_ = true;
    }

    if (pcm_sync) subtitle_pcm_sync_ = true;
    if (!stackchan.avatar().reserveSpeechPresentation() && !subtitle_pcm_sync_) return;

    // Diagnostic only: sample the first text packet's parsing/queueing
    // allocations. No changes to allocator, containers, or TTS timing.
    const bool measure_memory = !subtitle_memory_sampled_;
    const size_t internal_before = measure_memory
        ? heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : 0;
    const size_t largest_before = measure_memory
        ? heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : 0;
    const size_t psram_before = measure_memory
        ? heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : 0;

    std::string incoming(content);
    std::replace(incoming.begin(), incoming.end(), '\n', ' ');
    std::replace(incoming.begin(), incoming.end(), '\r', ' ');
    const auto& bubble = stackchan.avatar().getKeyElements().speechBubble;
    const auto segments = bubble
        ? bubble->splitSubtitle(incoming)
        : std::vector<std::string>{incoming};

    // Live playback consumes this queue; post-speech review shows only
    // any unread remainder, never the complete answer a second time.
    for (const auto& segment : segments) {
        if (!segment.empty()) subtitle_queue_.emplace_back(segment.data(), segment.size());
    }
    if (measure_memory) {
        subtitle_memory_sampled_ = true;
        ESP_LOGI(TAG,
                 "[MEM_SUBTITLE] first_packet bytes=%u parts=%u "
                 "internal=%u->%u largest=%u->%u psram=%u->%u",
                 static_cast<unsigned>(incoming.size()),
                 static_cast<unsigned>(subtitle_queue_.size()),
                 static_cast<unsigned>(internal_before),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(largest_before),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(psram_before),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
    }

    if (subtitle_pcm_sync_) {
        // Record main-task dispatch, not the provider's network timestamp.
        RecordTrace(TraceKind::Receive, static_cast<uint32_t>(incoming.size()),
                    subtitle_latest_playback_ms_, subtitle_next_playback_ms_);
        // The first page is due at PCM time zero; waiting for the next
        // progress callback only adds display lag after the text arrives.
        if (subtitle_speaking_ && !subtitle_playback_started_)
            AdvanceLiveSubtitle(subtitle_latest_playback_ms_, false);
    } else if (!subtitle_playback_started_) {
        AdvanceLiveSubtitle(subtitle_latest_playback_ms_, false);
    }
}
void SubtitleController::RefreshVisibleGlyphs()
{
    auto& stackchan = GetStackChan();
    if (!presentation_revision_ || !stackchan.hasAvatar() ||
        stackchan.avatar().speechRevision() != presentation_revision_) return;
    const auto& bubble = stackchan.avatar().getKeyElements().speechBubble;
    if (bubble) bubble->refreshGlyphs();
}
bool SubtitleController::KeepReviewOnClear() const
{
    if (subtitle_reviewing_ && (subtitle_displaying_ || !subtitle_queue_.empty())) {
        ESP_LOGI(TAG, "[SUBTITLE] keep review on chat clear (%u parts remaining)",
                 static_cast<unsigned>(subtitle_queue_.size()));
        return true;
    }
    return false;
}
void SubtitleController::SetHint(const char* text)
{
    startup_hint_text_ = text;
    hint_revision_ = GetStackChan().hasAvatar() ? GetStackChan().avatar().speechRevision() : 0;
}
bool SubtitleController::RemoveHint(const char* text)
{
    if (startup_hint_text_.empty() || startup_hint_text_ != text) return false;
    const uint32_t revision = hint_revision_;
    ClearHint();
    return GetStackChan().hasAvatar() && GetStackChan().avatar().clearSpeechIfCurrent(revision);
}

} // namespace stackchan::stage1
