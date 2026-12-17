#pragma once
#include <lvgl.h>
#include <cstdint>
#include <deque>
#include <string>
#include <hal/utils/psram_allocator.h>

namespace stackchan::stage1 {
class SubtitleController {
public:
    bool Speaking() const { return subtitle_speaking_; }
    void ResetSubtitleQueue();
    void BeginPlayback();
    void FinishPlayback();
    void ClearForLowBattery();
    void OnProgress(const char* role, const char* content);
    void Append(const char* content, bool pcm_sync = false);
    void RefreshVisibleGlyphs();
    bool KeepReviewOnClear() const;
    void SetHint(const char* text);
    bool HasHint() const { return !startup_hint_text_.empty(); }
    void ClearHint() { startup_hint_text_.clear(); hint_revision_ = 0; }
    bool RemoveHint(const char* text);
    static bool PresentationPending();
private:
    void AdvanceSubtitle();
    void AdvanceLiveSubtitle(uint32_t played_ms, bool at_phrase_boundary);
    void BeginSubtitleReview();
    enum class TraceKind : uint8_t { Receive, Present };
    struct TraceRecord { TraceKind kind; uint32_t bytes, played_ms, target_ms, tick_ms; };
    struct TraceBuffer { TraceRecord records[32]; uint32_t count = 0, dropped = 0; };
    TraceBuffer* subtitle_trace_ = nullptr; // lazily allocated, PSRAM only
    bool trace_attempted_ = false;
    void RecordTrace(TraceKind kind, uint32_t bytes, uint32_t played_ms, uint32_t target_ms);
    void FlushTrace(const char* reason);
    using SubtitleText = std::basic_string<char, std::char_traits<char>,
                                           stackchan::memory::PsramAllocator<char>>;
    // Only the local fallback hint is tracked, so its five-second timeout
    // cannot remove a newer live subtitle.
    SubtitleText startup_hint_text_;

    // Both deque nodes and subtitle text storage live in PSRAM.
    std::deque<SubtitleText, stackchan::memory::PsramAllocator<SubtitleText>> subtitle_queue_;
    bool subtitle_memory_sampled_ = false; // One allocation snapshot per response.
    lv_timer_t* subtitle_timer_ = nullptr;
    uint32_t subtitle_until_ms_ = 0;
    uint32_t presentation_revision_ = 0;
    uint32_t hint_revision_ = 0;
    bool subtitle_displaying_ = false;
    bool subtitle_speaking_ = false;
    bool subtitle_preview_shown_ = false;
    bool subtitle_reviewing_ = false;
    uint32_t subtitle_review_wait_until_ms_ = 0;
    uint32_t subtitle_next_playback_ms_ = 0;
    uint32_t subtitle_latest_playback_ms_ = 0;
    // Assistant text received before speaking belongs to the upcoming response,
    // not to the completed response's unread review queue.
    bool subtitle_prestart_queued_ = false;
    bool subtitle_playback_started_ = false;
    bool subtitle_pcm_sync_ = false;
    bool subtitle_playback_synced_ = false;
};
} // namespace stackchan::stage1
