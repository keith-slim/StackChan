#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_err.h"
#include "wake_audio_capture.h"

// 16kHz mono / 30ms window / 20ms step / 40 features.
// The detector is owned by the existing wake_word model mutex.
namespace micro_wake_word {
constexpr size_t NameBytes = 64;
constexpr size_t MaxModelBytes = 120 * 1024;
constexpr size_t FeedSamples = 320;
struct Metrics {
    uint32_t arena_capacity = 0, arena_used = 0, init_stack_free = 0;
    uint32_t frames = 0, warmup_remaining = 0, invoke_us = 0, max_invoke_us = 0;
    float score = 0, average = 0, peak = 0;
    // Diagnostics accumulated for the lifetime of the loaded engine.
    uint32_t detections = 0, resets = 0, input_samples = 0;
    bool capture_available = false;
    uint32_t captured_samples = 0;
    float average_peak = 0, armed_average_peak = 0, threshold = 0;
    float input_mean_square = 0, input_mean_square_peak = 0;
    int64_t last_feed_us = -1, last_invoke_us = -1, last_detection_us = -1;

    // Full input block supplied to the detector (not raw microphone PCM).
    void ObserveInput(const int16_t *samples, size_t count, float cutoff, int64_t now) {
        if (!count) return;
        uint64_t sum = 0;
        for (size_t i = 0; i < count; ++i) {
            const int32_t v = samples[i];
            sum += static_cast<uint32_t>(v * v);
        }
        input_samples = static_cast<uint32_t>(count);
        input_mean_square = static_cast<float>(sum) /
                            (static_cast<float>(count) * 1073741824.0f);
        if (input_mean_square > input_mean_square_peak)
            input_mean_square_peak = input_mean_square;
        threshold = cutoff;
        last_feed_us = now;
    }
    void ObserveAverage(bool warming) {
        if (average > average_peak) average_peak = average;
        if (!warming && average > armed_average_peak) armed_average_peak = average;
    }
};
struct Info {
    char name[NameBytes]{};
    uint32_t size = 0;
    uint32_t generation = 0;
};
bool Registered(Info &info);
esp_err_t Register(const char *name, const uint8_t *data, size_t size,
                   const char **detail = nullptr);
// RTC breadcrumb is retained on panic/watchdog reset, not persisted to SD.
void ReportPreviousCrash(int reset_reason);
bool BootBlocked();
void ClearBootBlock();
void MarkBoot(uint32_t stage);
Metrics ActiveMetrics();
// Copies the most recent PCM consumed by the frontend, oldest sample first.
size_t CopyRecentAudio(int16_t *samples, size_t capacity);
// Explicit training recording; only active during detector PCM input.
// A borrowed WAV is immutable until EndRecordingDownload() is called.
struct RecordingStatus {
    size_t samples = 0, target_samples = 0;
    bool recording = false, available = false, can_start = false;
    const char* reason = "idle";
};
esp_err_t StartRecording(unsigned seconds);
void StopRecording();
esp_err_t DiscardRecording();
RecordingStatus GetRecordingStatus();
const uint8_t* BeginRecordingDownload(size_t &size);
void EndRecordingDownload(bool sent);
esp_err_t Load();
void Release();
esp_err_t Reset();
esp_err_t Feed(const int16_t *samples, size_t count, float threshold, bool &detected);
bool Active();
const Info &ActiveInfo();
}
