#include "settings_manager.h"
#include <nvs.h>
#include <esp_err.h>
#include <esp_log.h>
#include <stackchan/config/perception_rate.h>
#include <atomic>
#include <mutex>

extern "C" void stackchan_nvs_commit_observer(void);

namespace stackchan::stage1 {
namespace {
constexpr const char* LOG_TAG = "STAGE1";
constexpr const char* CONFIG_NS = "sc_stage1";
constexpr const char* PERCEPTION_FPS_KEY = "track_fps";
std::atomic<int> perception_fps{0}; // zero means not loaded
std::mutex perception_settings_mutex;
constexpr const char* VIDEO_KEY = "track_video";
std::atomic<int> perception_video{0}; // zero means not loaded; low byte quality
constexpr int kDefaultVideo = 75;
bool ValidVideo(int value) {
    return (value>>8)<=1 && (value&255)>=1 && (value&255)<=100;
}
int LoadVideoLocked() {
    const int cached=perception_video.load(std::memory_order_relaxed);
    if(cached) return cached;
    int value=kDefaultVideo;
    nvs_handle_t handle;
    const auto opened=nvs_open(CONFIG_NS,NVS_READONLY,&handle);
    if(opened==ESP_OK) {
        uint16_t stored=0;
        const auto rc=nvs_get_u16(handle,VIDEO_KEY,&stored);
        nvs_close(handle);
        if(rc==ESP_OK && ValidVideo(stored)) value=stored;
        else if(rc!=ESP_ERR_NVS_NOT_FOUND)
            ESP_LOGW(LOG_TAG,"invalid tracking video setting; using RAW default");
    } else if(opened!=ESP_ERR_NVS_NOT_FOUND) {
        return value;
    }
    perception_video.store(value,std::memory_order_release);
    return value;
}

// Caller holds perception_settings_mutex. Missing/invalid key never alters
// unrelated scheduler settings.
int LoadPerceptionFpsLocked() {
    int fps = perception_fps.load(std::memory_order_relaxed);
    if (fps) return fps;
    fps = perception_rate::kDefaultFps;
    nvs_handle_t handle;
    const auto opened = nvs_open(CONFIG_NS, NVS_READONLY, &handle);
    if (opened == ESP_OK) {
        uint8_t stored = 0;
        const auto err = nvs_get_u8(handle, PERCEPTION_FPS_KEY, &stored);
        nvs_close(handle);
        if (err == ESP_OK && perception_rate::Valid(stored)) fps = stored;
        else if (err != ESP_ERR_NVS_NOT_FOUND)
            ESP_LOGW(LOG_TAG, "invalid tracking FPS setting; using default");
    } else if (opened != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(LOG_TAG, "tracking FPS NVS open failed: %s", esp_err_to_name(opened));
        return fps; // Retry on a later call after transient NVS failure.
    }
    perception_fps.store(fps, std::memory_order_release);
    return fps;
}
}
Config SettingsManager::Load() {
    (void)PerceptionFps(); // Cache the tracking limit before the conversation worker starts.
    (void)PerceptionVideo();
    Config cfg{}; // Preserve the stage-1 defaults when no settings exist.
    nvs_handle_t handle;
    esp_err_t err = nvs_open(CONFIG_NS, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) return cfg;
    if (err != ESP_OK) {
        ESP_LOGW(LOG_TAG, "config NVS open failed: %s; using defaults", esp_err_to_name(err));
        return cfg;
    }
    uint8_t theatre = cfg.theatre, naps = cfg.naps;
    // Missing keys retain their defaults, allowing forward-compatible upgrades.
    nvs_get_u16(handle, "wake_min", &cfg.wake_minute);
    nvs_get_u16(handle, "sleep_min", &cfg.sleep_minute);
    nvs_get_u8(handle, "theatre", &theatre);
    nvs_get_u8(handle, "naps", &naps);
    nvs_get_u8(handle, "nap_chance", &cfg.nap_chance);
    nvs_get_u16(handle, "theatre_lo", &cfg.theatre_min_seconds);
    nvs_get_u16(handle, "theatre_hi", &cfg.theatre_max_seconds);
    nvs_get_u16(handle, "nap_idle_lo", &cfg.nap_idle_min_minutes);
    nvs_get_u16(handle, "nap_idle_hi", &cfg.nap_idle_max_minutes);
    nvs_get_u16(handle, "nap_sleep_lo", &cfg.nap_sleep_min_minutes);
    nvs_get_u16(handle, "nap_sleep_hi", &cfg.nap_sleep_max_minutes);
    nvs_close(handle);
    if (theatre > 1 || naps > 1) return Config{};
    cfg.theatre = theatre != 0;
    cfg.naps = naps != 0;
    if (!ValidConfig(cfg)) {
        ESP_LOGW(LOG_TAG, "invalid stage-1 NVS config; using defaults");
        return Config{};
    }
    return cfg;
}

bool SettingsManager::Save(const Config& cfg) {
    if (!ValidConfig(cfg)) return false;
    nvs_handle_t handle;
    const esp_err_t opened = nvs_open(CONFIG_NS, NVS_READWRITE, &handle);
    if (opened != ESP_OK) {
        ESP_LOGE(LOG_TAG, "config NVS open failed: %s", esp_err_to_name(opened));
        return false;
    }
    esp_err_t err = nvs_set_u16(handle, "wake_min", cfg.wake_minute);
    if (err == ESP_OK) err = nvs_set_u16(handle, "sleep_min", cfg.sleep_minute);
    if (err == ESP_OK) err = nvs_set_u8(handle, "theatre", cfg.theatre ? 1 : 0);
    if (err == ESP_OK) err = nvs_set_u8(handle, "naps", cfg.naps ? 1 : 0);
    if (err == ESP_OK) err = nvs_set_u8(handle, "nap_chance", cfg.nap_chance);
    if (err == ESP_OK) err = nvs_set_u16(handle, "theatre_lo", cfg.theatre_min_seconds);
    if (err == ESP_OK) err = nvs_set_u16(handle, "theatre_hi", cfg.theatre_max_seconds);
    if (err == ESP_OK) err = nvs_set_u16(handle, "nap_idle_lo", cfg.nap_idle_min_minutes);
    if (err == ESP_OK) err = nvs_set_u16(handle, "nap_idle_hi", cfg.nap_idle_max_minutes);
    if (err == ESP_OK) err = nvs_set_u16(handle, "nap_sleep_lo", cfg.nap_sleep_min_minutes);
    if (err == ESP_OK) err = nvs_set_u16(handle, "nap_sleep_hi", cfg.nap_sleep_max_minutes);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err == ESP_OK) stackchan_nvs_commit_observer();
    else ESP_LOGE(LOG_TAG, "config NVS save failed: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

bool SettingsManager::Apply(Clock& clock, const Config& config) {
    if (!ValidConfig(config) || !Save(config)) return false;
    return clock.SetConfig(config);
}
int SettingsManager::PerceptionFps() {
    const int cached = perception_fps.load(std::memory_order_acquire);
    if (cached) return cached;
    std::lock_guard<std::mutex> lock(perception_settings_mutex);
    return LoadPerceptionFpsLocked();
}

bool SettingsManager::SavePerceptionFps(int fps) {
    if (!perception_rate::Valid(fps)) return false;
    {
        std::lock_guard<std::mutex> lock(perception_settings_mutex);
        if (LoadPerceptionFpsLocked() == fps && perception_fps.load(std::memory_order_relaxed)) return true;
        nvs_handle_t handle;
        auto err = nvs_open(CONFIG_NS, NVS_READWRITE, &handle);
        if (err == ESP_OK) {
            err = nvs_set_u8(handle, PERCEPTION_FPS_KEY, static_cast<uint8_t>(fps));
            if (err == ESP_OK) err = nvs_commit(handle);
            nvs_close(handle);
        }
        if (err != ESP_OK) {
            ESP_LOGE(LOG_TAG, "tracking FPS NVS save failed: %s", esp_err_to_name(err));
            return false;
        }
        perception_fps.store(fps, std::memory_order_release);
    }
    stackchan_nvs_commit_observer();
    ESP_LOGI(LOG_TAG, "[TRACK_RATE] fps=%d", fps);
    return true;
}
SettingsManager::TrackingVideo SettingsManager::PerceptionVideo() {
    int value=perception_video.load(std::memory_order_acquire);
    if(!value) {
        std::lock_guard<std::mutex> lock(perception_settings_mutex);
        value=LoadVideoLocked();
    }
    return {bool(value>>8),value&255};
}
bool SettingsManager::SavePerceptionVideo(TrackingVideo video) {
    if(video.quality<1 || video.quality>100) return false;
    const int value=(video.mjpeg?256:0)|video.quality;
    {
        std::lock_guard<std::mutex> lock(perception_settings_mutex);
        if(LoadVideoLocked()==value && perception_video.load(std::memory_order_relaxed)) return true;
        nvs_handle_t handle;
        auto rc=nvs_open(CONFIG_NS,NVS_READWRITE,&handle);
        if(rc==ESP_OK) {
            rc=nvs_set_u16(handle,VIDEO_KEY,static_cast<uint16_t>(value));
            if(rc==ESP_OK) rc=nvs_commit(handle);
            nvs_close(handle);
        }
        if(rc!=ESP_OK) {
            ESP_LOGE(LOG_TAG,"tracking video NVS save failed: %s",esp_err_to_name(rc));
            return false;
        }
        perception_video.store(value,std::memory_order_release);
    }
    stackchan_nvs_commit_observer();
    ESP_LOGI(LOG_TAG,"[TRACK_VIDEO] codec=%s quality=%d",video.mjpeg?"mjpeg":"raw",video.quality);
    return true;
}
} // namespace stackchan::stage1
