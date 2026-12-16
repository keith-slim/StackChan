#pragma once

#include <cstring>

// Wake-word model selection shared by the Web UI, NVS persistence and the
// AFE hook. Model ids match the ESP-SR model names packed in assets, plus
// the uploaded microWakeWord selector (same ids as S3-stackchan).
namespace stackchan::stage1::wake_model {

inline constexpr char kHiStackChan[] = "wn9l_histackchan_tts3";
inline constexpr char kHiEsp[] = "wn9_hiesp";
inline constexpr char kKonnichihaEsp[] = "wn9l_ja_konnichihaesp_tts3";
inline constexpr char kMicro[] = "micro_wake_word";
// Fallback when the selected detector cannot run.
inline constexpr char kFallback[] = "wn9l_histackchan_tts3";
// S3-stackchan default sensitivity; used for micro when the shared
// WakeNet threshold setting is 0 (model default).
inline constexpr int kMicroDefaultThresholdPercent = 60;

inline bool IsWakeNetModel(const char* model) {
    return model != nullptr &&
           (std::strcmp(model, kHiStackChan) == 0 || std::strcmp(model, kHiEsp) == 0 ||
            std::strcmp(model, kKonnichihaEsp) == 0);
}

inline bool IsSupportedModel(const char* model) {
    return IsWakeNetModel(model) || (model != nullptr && std::strcmp(model, kMicro) == 0);
}

// Normalize a stored/requested id; unknown values fall back to the
// previously shipped fixed model so old NVS data keeps working.
inline const char* Normalize(const char* model) {
    if (model == nullptr) return kFallback;
    if (std::strcmp(model, kHiStackChan) == 0) return kHiStackChan;
    if (std::strcmp(model, kHiEsp) == 0) return kHiEsp;
    if (std::strcmp(model, kKonnichihaEsp) == 0) return kKonnichihaEsp;
    if (std::strcmp(model, kMicro) == 0) return kMicro;
    return kFallback;
}

inline bool IsMicro(const char* model) {
    return model != nullptr && std::strcmp(model, kMicro) == 0;
}

// Shared sensitivity setting: 0 = model default, else 40..90 (percent).
inline float MicroThreshold(int setting_percent) {
    const int percent = setting_percent == 0 ? kMicroDefaultThresholdPercent : setting_percent;
    return percent / 100.0f;
}

// A WakeNet-to-WakeNet change cannot be applied to a running AFE instance
// (no remove API); it takes effect after reboot. Micro<->WakeNet switches
// live by toggling WakeNet in the AFE and feeding PCM to the micro detector.
inline bool NeedsReboot(const char* active, const char* selected) {
    return IsWakeNetModel(active) && IsWakeNetModel(selected) &&
           std::strcmp(active, selected) != 0;
}

}  // namespace stackchan::stage1::wake_model
