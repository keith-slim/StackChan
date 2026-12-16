#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_err.h"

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
esp_err_t Load();
void Release();
esp_err_t Reset();
esp_err_t Feed(const int16_t *samples, size_t count, float threshold, bool &detected);
bool Active();
const Info &ActiveInfo();
}
