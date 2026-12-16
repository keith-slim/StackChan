#include <sdkconfig.h>
#if CONFIG_WAKE_WORD_SWITCHING
#include "wake_model.h"

#include <atomic>
#include <cstring>
#include <mutex>

#include <esp_log.h>
#include <esp_system.h>
#include <nvs.h>

// Shared sensitivity setting owned by the xiaozhi AFE engine.
namespace WakeNetThreshold {
int Get();
}

extern "C" void stackchan_nvs_commit_observer(void) __attribute__((weak));

namespace stackchan::stage1::wake_model {
namespace {
constexpr char TAG[] = "WAKE_MODEL";
constexpr char kNamespace[] = "audio";
constexpr char kKey[] = "wake_model";

std::mutex mutex;
// Index into kModels; -1 = not loaded from NVS yet.
std::atomic<int> selected_index{-1};
// Detector the AFE should run right now: true = micro, false = WakeNet.
// Set by ApplySelection(); read by the AFE hook every frame.
std::atomic<bool> micro_active{false};
// WakeNet model the AFE was created with (set by hook at init).
char afe_wakenet_model[32] = "wn9l_histackchan_tts3";
std::atomic<uint32_t> generation{0};

constexpr const char* kModels[] = {kHiStackChan, kHiEsp, kKonnichihaEsp, kMicro};

int IndexOf(const char* model) {
    const char* normalized = Normalize(model);
    for (int i = 0; i < 4; ++i) {
        if (std::strcmp(normalized, kModels[i]) == 0) return i;
    }
    return 0;
}

const char* SelectedLocked() {
    int index = selected_index.load();
    if (index < 0) {
        char stored[32] = {};
        size_t length = sizeof(stored);
        nvs_handle_t handle;
        if (nvs_open(kNamespace, NVS_READONLY, &handle) == ESP_OK) {
            if (nvs_get_str(handle, kKey, stored, &length) != ESP_OK) stored[0] = '\0';
            nvs_close(handle);
        }
        index = IndexOf(stored);
        int uninitialized = -1;
        if (!selected_index.compare_exchange_strong(uninitialized, index)) index = uninitialized;
    }
    return kModels[index];
}

// Bring the micro detector in line with the selection. Caller holds mutex.
// Failure leaves micro_active=false so the AFE keeps WakeNet (fallback).
void ApplySelectionLocked() {
    const char* selected = SelectedLocked();
    if (!IsMicro(selected)) {
        micro_active.store(false);
        micro_wake_word::Release();
        generation.fetch_add(1);
        return;
    }
    if (micro_wake_word::BootBlocked()) {
        ESP_LOGW(TAG, "micro model boot-blocked; WakeNet fallback");
        micro_active.store(false);
        generation.fetch_add(1);
        return;
    }
    micro_wake_word::Info info{};
    if (!micro_wake_word::Registered(info)) {
        ESP_LOGW(TAG, "micro selected but none registered; WakeNet fallback");
        micro_active.store(false);
        generation.fetch_add(1);
        return;
    }
    if (!micro_wake_word::Active() ||
        micro_wake_word::ActiveInfo().generation != info.generation) {
        const esp_err_t err = micro_wake_word::Load();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "micro load failed: %s; WakeNet fallback", esp_err_to_name(err));
            micro_active.store(false);
            generation.fetch_add(1);
            return;
        }
    } else {
        micro_wake_word::Reset();
    }
    micro_active.store(true);
    generation.fetch_add(1);
    ESP_LOGI(TAG, "micro wake word active: %s", info.name);
}

}  // namespace

void ReportPreviousCrash() {
    micro_wake_word::ReportPreviousCrash(static_cast<int>(esp_reset_reason()));
}

Status GetStatus() {
    std::lock_guard<std::mutex> lock(mutex);
    Status status{};
    const char* selected = SelectedLocked();
    std::strncpy(status.selected, selected, sizeof(status.selected) - 1);
    const char* active = micro_active.load() ? kMicro : afe_wakenet_model;
    std::strncpy(status.active, active, sizeof(status.active) - 1);
    micro_wake_word::Info info{};
    status.micro_registered = micro_wake_word::Registered(info);
    if (status.micro_registered) {
        std::strncpy(status.micro_name, info.name, sizeof(status.micro_name) - 1);
        status.micro_size = info.size;
        status.micro_generation = info.generation;
    }
    status.boot_blocked = micro_wake_word::BootBlocked();
    status.reboot_required = NeedsReboot(active, selected) ||
                             (IsMicro(selected) && !micro_active.load() &&
                              status.micro_registered && !status.boot_blocked);
    status.metrics = micro_wake_word::ActiveMetrics();
    return status;
}

bool Select(const char* model) {
    if (!IsSupportedModel(model)) return false;
    std::lock_guard<std::mutex> lock(mutex);
    nvs_handle_t handle;
    if (nvs_open(kNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    esp_err_t err = nvs_set_str(handle, kKey, model);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "selection save failed: %s", esp_err_to_name(err));
        return false;
    }
    selected_index.store(IndexOf(model));
    if (stackchan_nvs_commit_observer) stackchan_nvs_commit_observer();
    // An explicit user selection retries a boot-blocked micro model (S3 parity).
    if (IsMicro(model)) micro_wake_word::ClearBootBlock();
    ApplySelectionLocked();
    return true;
}

bool RegisterMicro(const char* name, const uint8_t* data, size_t size, const char** detail) {
    const esp_err_t err = micro_wake_word::Register(name, data, size, detail);
    if (err != ESP_OK) return false;
    std::lock_guard<std::mutex> lock(mutex);
    if (IsMicro(SelectedLocked())) {
        micro_wake_word::ClearBootBlock();
        ApplySelectionLocked();
    }
    return true;
}

}  // namespace stackchan::stage1::wake_model

// Hooks consumed by the xiaozhi AFE engine (weak there, opt-in via
// CONFIG_WAKE_WORD_SWITCHING). Keep these cheap: called per AFE frame.
extern "C" {

// WakeNet model the AFE should be created with: the selected WakeNet model,
// or the fallback while micro is selected.
const char* stackchan_wake_wakenet_model() {
    using namespace stackchan::stage1::wake_model;
    std::lock_guard<std::mutex> lock(mutex);
    const char* selected = SelectedLocked();
    return IsWakeNetModel(selected) ? selected : kFallback;
}

void stackchan_wake_afe_created(const char* wakenet_model) {
    using namespace stackchan::stage1::wake_model;
    std::lock_guard<std::mutex> lock(mutex);
    std::strncpy(afe_wakenet_model, Normalize(wakenet_model), sizeof(afe_wakenet_model) - 1);
    afe_wakenet_model[sizeof(afe_wakenet_model) - 1] = '\0';
    // First AFE creation is the boot-time apply point for micro selection.
    ApplySelectionLocked();
}

bool stackchan_wake_micro_active() {
    return stackchan::stage1::wake_model::micro_active.load();
}

// Startup greeting call name override: only the custom micro model has
// a registered name worth announcing. WakeNet keeps the existing
// esp_srmodel wake words, including when micro fell back to WakeNet.
bool stackchan_wake_display_name(char* name, size_t capacity) {
    using namespace stackchan::stage1::wake_model;
    if (name == nullptr || capacity == 0 || !micro_active.load()) return false;
    std::lock_guard<std::mutex> lock(mutex);
    micro_wake_word::Info info{};
    if (!micro_wake_word::Registered(info) || info.name[0] == '\0') return false;
    const size_t length = std::strlen(info.name);
    if (length >= capacity) return false;
    std::memcpy(name, info.name, length + 1);
    return true;
}

uint32_t stackchan_wake_generation() {
    return stackchan::stage1::wake_model::generation.load();
}

// Feed AFE PCM to the micro detector. Returns 1 on detection (name copied),
// 0 otherwise, -1 on detector error (caller falls back to WakeNet).
int stackchan_wake_micro_feed(const int16_t* samples, size_t count, char* name, size_t capacity) {
    using namespace stackchan::stage1::wake_model;
    if (!micro_active.load()) return 0;
    bool detected = false;
    const float threshold = MicroThreshold(WakeNetThreshold::Get());
    const esp_err_t err = micro_wake_word::Feed(samples, count, threshold, detected);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "micro feed failed: %s; WakeNet fallback", esp_err_to_name(err));
        micro_active.store(false);
        generation.fetch_add(1);
        return -1;
    }
    if (!detected) return 0;
    micro_wake_word::Info info{};
    const char* label = micro_wake_word::Registered(info) ? info.name : "micro";
    if (name && capacity) {
        std::strncpy(name, label, capacity - 1);
        name[capacity - 1] = '\0';
    }
    micro_wake_word::Reset();
    return 1;
}

}  // extern "C"

#endif  // CONFIG_WAKE_WORD_SWITCHING
