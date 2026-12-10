#include "sensor_monitor.h"
#include <hal/board/hal_bridge.h>
#include <hal/drivers/LTR5XX/LTR5XX.h>
#include <hal/drivers/GC0308/GC0308_Control.h>
#include <stackchan/config/low_battery.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <nvs.h>
#include <atomic>
#include <cerrno>
#include <mutex>
#include <memory>
#include <algorithm>
#include <new>

extern "C" void stackchan_nvs_commit_observer(void);
namespace stackchan::stage1::sensors {
namespace {
constexpr const char* kTag = "SENSOR";
constexpr const char* kNs = "sc_sensors";
constexpr const char* kKey = "settings_v2";
constexpr const char* kOldKey = "settings_v1";
constexpr int64_t kSampleMs = 5000;
std::mutex state_mutex, save_mutex;
std::once_flag loaded;
Settings config;
Snapshot sample;
std::atomic<bool> running{false};
std::atomic<int64_t> next_ms{0};
int64_t last_log_ms = 0;
// Apply persisted controls once at boot even with monitoring disabled.
std::atomic<int> handled_revision{-1};
std::unique_ptr<LTR5XX> ltr;
int applied_ltr_gain = 0, applied_ltr_ms = 0;
bool ltr_active = false;
GC0308_Control::Settings baseline{};
bool baseline_valid = false, camera_modified = false, camera_applied = false;
Settings last_camera_config{};
// Non-transient mode failures are retried only on the next explicit save.
std::atomic<int> failed_resolution_revision{-1};
int failed_resolution_rc = 0;
bool sameCamera(const Settings& a, const Settings& b) {
    return a.camera_override == b.camera_override && a.target_y == b.target_y &&
           a.auto_exposure == b.auto_exposure && a.exposure_lines == b.exposure_lines &&
           a.global_gain == b.global_gain && a.pre_limit == b.pre_limit && a.post_limit == b.post_limit;
}
int64_t Now() { return esp_timer_get_time() / 1000; }
int GainCode(int gain) {
    switch (gain) { case 1:return 0; case 2:return 1; case 4:return 2; case 8:return 3; case 48:return 6; case 96:return 7; default:return -1; }
}
int TimeCode(int ms) {
    switch(ms) {case 50:return 1;case 100:return 0;case 150:return 4;case 200:return 2;
                case 250:return 5;case 300:return 6;case 350:return 7;case 400:return 3;default:return -1;}
}
void Load() {
    std::call_once(loaded, [] {
        nvs_handle_t h;
        Settings value{};
        if (nvs_open(kNs, NVS_READONLY, &h) == ESP_OK) {
            size_t size = sizeof(value);
            auto rc = nvs_get_blob(h, kKey, &value, &size);
            if (rc == ESP_ERR_NVS_NOT_FOUND) {
                size = sizeof(value);
                rc = nvs_get_blob(h, kOldKey, &value, &size);
                // Previously this checkbox was inert with override disabled.
                // Do not activate a hidden old manual-exposure preference.
                if (rc == ESP_OK && !value.camera_override) value.auto_exposure = 1;
            }
            nvs_close(h);
            if (rc == ESP_OK && size == sizeof(value) && Valid(value)) config = value;
        }
    });
}
// LTR553 datasheet / Zephyr ltr55x: measured gain code and integration time.
// Zero channels in darkness are valid; high IR ratio is outside the formula.
double Lux(int ch0, int ch1, int status, int ms) {
    static constexpr int gains[] = {1,2,4,8,0,0,48,96};
    const int gain = gains[(status >> 4) & 7];
    if (!gain || (status & 0x80) || ch0 == 65535 || ch1 == 65535) return -1;
    if (!ch0 && !ch1) return 0;
    const double ratio = double(ch1) / (ch0 + ch1);
    double value;
    if (ratio < .45) value = 1.7743*ch0 + 1.1059*ch1;
    else if (ratio < .64) value = 4.2785*ch0 - 1.9548*ch1;
    else if (ratio < .85) value = .5926*ch0 + .1185*ch1;
    else return -1;
    return std::max(0.0, value * 100 / (gain * ms));
}
void SampleLtr(const Settings& s, Snapshot& out) {
    if (!s.ltr_enabled) {
        if (ltr_active && ltr) {
            const bool ps = ltr->setPsMode(LTR5XX_PS_STAND_BY_MODE);
            const bool als = ltr->setAlsMode(LTR5XX_ALS_STAND_BY_MODE);
            if (!ps || !als) { out.ltr_rc = -EIO; return; }
        }
        ltr_active = false;
        out.ltr_rc = -ENODATA;
        return;
    }
    if (!ltr) ltr.reset(new(std::nothrow) LTR5XX(hal_bridge::board_get_i2c_bus()));
    if (!ltr) { out.ltr_rc = -ENOMEM; return; }
    if (!ltr_active || applied_ltr_gain != s.als_gain || applied_ltr_ms != s.als_ms) {
        Ltr5xx_Init_Basic_Para basic = LTR5XX_BASE_PARA_CONFIG_DEFAULT;
        basic.als_gain = GainCode(s.als_gain);
        basic.als_integration_time = TimeCode(s.als_ms);
        Ltr5xx_Init_Interrupt_Para interrupts = LTR5XX_INTERRUPT_PARA_CONFIG_DEFAULT;
        ltr_active = false;
        if (!ltr->begin(&basic) || !ltr->begin(&interrupts) ||
            !ltr->setPsSaturationIndicator(true) ||
            !ltr->setAlsMode(LTR5XX_ALS_ACTIVE_MODE) || !ltr->setPsMode(LTR5XX_PS_ACTIVE_MODE)) {
            const bool als = ltr->setAlsMode(LTR5XX_ALS_STAND_BY_MODE);
            const bool ps = ltr->setPsMode(LTR5XX_PS_STAND_BY_MODE);
            ltr_active = !als || !ps;
            applied_ltr_gain = 0; applied_ltr_ms = 0;
            out.ltr_rc = -EIO;
            return;
        }
        ltr_active = true;
        applied_ltr_gain = s.als_gain;
        applied_ltr_ms = s.als_ms;
        out.ltr_rc = -EAGAIN; // first conversion ready on next poll
        return;
    }
    uint8_t status = 0;
    if (!ltr->getStatus(status)) { out.ltr_rc = -EIO; return; }
    out.als_status=status;
    out.als_ms=applied_ltr_ms;
    static constexpr int gains[] = {1,2,4,8,0,0,48,96};
    if (status & 4) {
        const int gain=gains[(status >> 4) & 7];
        out.als_gain=gain ? gain : -1;
    }
    bool ok = true;
    if (status & 4) {
        uint16_t a, b;
        if (ltr->getAlsChannels(a,b)) {
            out.ch0 = a; out.ch1 = b; out.lux = Lux(a,b,status,s.als_ms);
        } else ok = false;
    }
    if (status & 1) {
        uint16_t ps; bool sat;
        if (ltr->getPsValue(ps,&sat)) {
            out.proximity = ps; out.saturated = sat;
            out.near = sat ? -1 : int(ps >= s.proximity_threshold);
        } else ok = false;
    }
    out.ltr_rc = !ok ? -EIO : (out.ch0 < 0 && out.proximity < 0 ? -EAGAIN : 0);
}
// Optional log-only measurement; never changes the outcome of camera sampling.
struct ColorSample {
    GC0308_Control::ColorDiagnostics value{};
    int rc=-ENODATA;
    bool attempted=false;
};
void SampleCamera(const Settings& s, Snapshot& out, bool idle, ColorSample* color) {
    // AEC is independent of the optional target/gain override.
    const bool custom = s.camera_override || !s.auto_exposure;
    const bool need_apply = custom ?
        (!camera_modified || !camera_applied || !sameCamera(s,last_camera_config)) : camera_modified;
    const int target_width = s.resolution ? s.resolution : out.resolution_default;
    const bool check_resolution = out.revision != handled_revision.load() ||
        (target_width && target_width != out.resolution_width);
    if (!s.camera_monitor && !need_apply && !check_resolution) {
        out.camera_rc = -ENODATA; out.apply_rc = 0; return;
    }
    auto* camera = hal_bridge::board_get_camera();
    if (!camera) {
        out.camera_rc = out.apply_rc = -ENODEV;
        if (check_resolution) out.resolution_rc = -ENODEV;
        return;
    }
    out.apply_rc=need_apply ? -EAGAIN : 0;
    bool resolution_checked = false;
    out.camera_rc = camera->WithSensorControl([&](GC0308_Control& control) {
        int rc;
        GC0308_Control::Format fmt{};
        if ((rc = control.GetFormat(fmt))) return rc;
        resolution_checked = true;
        out.resolution_width = fmt.width;
        if (target_width && target_width != fmt.width) {
            if (failed_resolution_revision.load() == out.revision) {
                out.resolution_rc = failed_resolution_rc;
            } else if (!idle) {
                out.resolution_rc = -EAGAIN;
            } else {
                out.resolution_rc = camera->SetResolutionLocked(control, target_width);
                if (out.resolution_rc && out.resolution_rc != -EAGAIN && out.resolution_rc != -EBUSY) {
                    failed_resolution_rc = out.resolution_rc;
                    failed_resolution_revision.store(out.revision);
                }
                ESP_LOGI(kTag,"[SENSOR] resolution=%d->%d rc=%d",fmt.width,target_width,out.resolution_rc);
                if (out.resolution_rc == -ENOTRECOVERABLE) {
                    out.resolution_width = 0;
                    return out.resolution_rc;
                }
                if ((rc = control.GetFormat(fmt))) { out.resolution_width=0; return rc; }
                out.resolution_width=fmt.width;
            }
        } else {
            out.resolution_rc = target_width || !s.resolution ? 0 : -ENOTSUP;
        }
        out.width=fmt.width; out.height=fmt.height; out.fps=fmt.fps; out.format=static_cast<int>(fmt.format);
        out.vga_supported = out.qvga_supported = 0;
        for (uint32_t i=0;i<32;++i) {
            GC0308_Control::Format f{};
            if (control.EnumerateFormat(i,f)) break;
            if (f.format != fmt.format || f.port != fmt.port || f.xclk != fmt.xclk) continue;
            if (f.width==640 && f.height==480) out.vga_supported=1;
            if (f.width==320 && f.height==240) out.qvga_supported=1;
        }
        // A configuration-only pass must not sample live camera registers.
        if (!s.camera_monitor && !need_apply) return 0;
        GC0308_Control::Settings current{};
        if ((rc=control.ReadSettings(current))) return rc;
        if (!baseline_valid) { baseline=current; baseline_valid=true; }
        if (need_apply && idle && hal_bridge::is_xiaozhi_idle()) {
            GC0308_Control::Settings desired=baseline;
            if (s.camera_override) {
                desired.target_y=s.target_y; desired.global_gain=s.global_gain;
                desired.pre_gain_limit=s.pre_limit; desired.post_gain_limit=s.post_limit;
            }
            desired.auto_exposure=s.auto_exposure != 0;
            if (!desired.auto_exposure) desired.exposure_lines=s.exposure_lines;
            // Even a partial failure must remain eligible for restoring baseline.
            camera_modified=true; camera_applied=false;
            out.apply_rc=control.RestoreSettings(desired);
            if (!out.apply_rc) { camera_modified=custom; camera_applied=custom; last_camera_config=s; }
            if (s.camera_monitor && (rc=control.ReadSettings(current))) return rc;
        }
        if (!s.camera_monitor) return 0;
        out.target=current.target_y; out.aec=current.auto_exposure;
        out.exposure=current.exposure_lines; out.gain=current.global_gain;
        out.pre_limit=current.pre_gain_limit; out.post_limit=current.post_gain_limit;
        uint8_t value;
        if ((rc=control.GetAverageLuma(value))) return rc;
        out.luma=value;
        if ((rc=control.ReadRegister(0x51,value))) return rc;
        out.pre_gain=value;
        if ((rc=control.ReadRegister(0x52,value))) return rc;
        out.post_gain=value;
        if (color) {
            color->attempted=true;
            color->rc=control.ReadColorDiagnostics(color->value);
        }
        return 0;
    });
    if (out.camera_rc && need_apply && out.apply_rc != 0) out.apply_rc=out.camera_rc;
    if (!resolution_checked && check_resolution) {
        out.resolution_rc=failed_resolution_revision.load()==out.revision ? failed_resolution_rc : out.camera_rc;
        if (out.camera_rc==-ENODEV) out.resolution_width=0;
    }
    if (!s.camera_monitor && out.camera_rc==0) out.camera_rc=-ENODATA;
}
void Worker(void*) {
    Settings s; Snapshot out; int revision;
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        s=config; revision=sample.revision;
        out.boot_rc=sample.boot_rc; out.boot_resolution=sample.boot_resolution;
        out.resolution_width=sample.resolution_width; out.resolution_default=sample.resolution_default;
        out.resolution_rc=sample.resolution_rc;
        out.vga_supported=sample.vga_supported; out.qvga_supported=sample.qvga_supported;
    }
    out.revision=revision; out.sampled_ms=Now();
    const bool idle=hal_bridge::is_xiaozhi_idle();
    const bool log_due=s.log_enabled && (s.ltr_enabled || s.camera_monitor) && (last_log_ms==0 ||
        out.sampled_ms-last_log_ms>=int64_t(s.log_seconds)*1000);
    ColorSample color;
    if (!stackchan::low_battery::Active()) {
        SampleLtr(s,out);
        auto* camera=hal_bridge::board_get_camera();
        const int recovery_rc=idle && camera && camera->RecoveryPending() ? camera->RecoverIfIdle() : 0;
        SampleCamera(s,out,idle,log_due && s.camera_monitor ? &color : nullptr);
        if (recovery_rc==-ENOTRECOVERABLE || recovery_rc==-ENODEV) {
            out.camera_rc=recovery_rc;
            out.resolution_width=0;
            out.resolution_rc=recovery_rc;
        }
    } else { out.ltr_rc=out.camera_rc=out.apply_rc=-EAGAIN; }
    const bool controls_applied = out.apply_rc==0 && (!s.ltr_enabled ? !ltr_active :
        ltr_active && applied_ltr_gain==s.als_gain && applied_ltr_ms==s.als_ms);
    const bool all_applied = controls_applied && out.resolution_rc==0;
    if (all_applied || (controls_applied && failed_resolution_revision.load()==revision))
        handled_revision.store(revision);
    bool publish=false;
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        if (sample.revision==revision) {
            out.vision_ms=sample.vision_ms; out.vision_capture_ms=sample.vision_capture_ms;
            out.frame=sample.frame; out.vision_valid=sample.vision_valid;
            out.face=sample.face; out.body=sample.body;
            out.applied_revision=all_applied ? revision : sample.applied_revision;
            sample=out; publish=true;
        }
    }
    if (publish && log_due) {
        last_log_ms=out.sampled_ms;
        ESP_LOGI(kTag,"[SENSOR] ms=%lld LTR rc=%d ch=%d/%d lux=%.2f g=%d it=%d st=%d ps=%d sat=%d near=%d GC rc=%d %dx%d y=%d/%d ae=%d exp=%d gain=%d/%d/%d lim=%d/%d apply=%d",
            (long long)out.sampled_ms,out.ltr_rc,out.ch0,out.ch1,out.lux,out.als_gain,out.als_ms,out.als_status,out.proximity,out.saturated,out.near,
            out.camera_rc,out.width,out.height,out.luma,out.target,out.aec,out.exposure,out.gain,out.pre_gain,out.post_gain,out.pre_limit,out.post_limit,out.apply_rc);
        if (color.attempted) {
            const auto& v=color.value;
            if (color.rc==0) {
                ESP_LOGI(kTag,"[SENSOR] color ms=%lld %dx%d rc=0 isp20=%02x isp21=%02x awb22=%02x fmt24=%02x rgb5a5b5c=%02x/%02x/%02x int68=%02x edge73=%02x edge77=%02x meterf7f8=%02x/%02x orient14=%02x",
                    (long long)out.sampled_ms,out.width,out.height,
                    unsigned(v.isp1),unsigned(v.isp2),unsigned(v.awb),unsigned(v.output),
                    unsigned(v.red),unsigned(v.green),unsigned(v.blue),unsigned(v.interpolation),
                    unsigned(v.edge),unsigned(v.edge_gain),unsigned(v.meter_x),unsigned(v.meter_y),
                    unsigned(v.orientation));
            } else {
                ESP_LOGI(kTag,"[SENSOR] color ms=%lld %dx%d rc=%d",
                    (long long)out.sampled_ms,out.width,out.height,color.rc);
            }
        }
        if (out.vision_ms) {
            ESP_LOGI(kTag,"[SENSOR_VISION] sample_ms=%lld frame=%lu capture_ms=%lld result_ms=%lld valid=%d face=%d body=%d",
                (long long)out.sampled_ms,(unsigned long)out.frame,(long long)out.vision_capture_ms,
                (long long)out.vision_ms,out.vision_valid,out.face,out.body);
        }
    }
    running.store(false,std::memory_order_release);
    vTaskDeleteWithCaps(nullptr);
}
}
bool Valid(const Settings& s) {
    auto flag=[](int v){return v==0 || v==1;};
    return flag(s.ltr_enabled)&&flag(s.camera_monitor)&&flag(s.log_enabled)&&
        s.log_seconds>=10&&s.log_seconds<=3600&&GainCode(s.als_gain)>=0&&TimeCode(s.als_ms)>=0&&
        s.proximity_threshold>=0&&s.proximity_threshold<=2047&&
        (s.resolution==0||s.resolution==320||s.resolution==640)&&flag(s.camera_override)&&
        s.target_y>=0&&s.target_y<=255&&flag(s.auto_exposure)&&
        s.exposure_lines>=1&&s.exposure_lines<=4095&&s.global_gain>=1&&s.global_gain<=63&&
        s.pre_limit>=0&&s.pre_limit<=255&&s.post_limit>=0&&s.post_limit<=255;
}
Settings GetSettings() { Load(); std::lock_guard<std::mutex> lock(state_mutex); return config; }
Snapshot Read() { Load(); std::lock_guard<std::mutex> lock(state_mutex); return sample; }
bool Save(const Settings& s) {
    if (!Valid(s)) return false;
    Load();
    std::lock_guard<std::mutex> save_lock(save_mutex);
    nvs_handle_t h;
    if (nvs_open(kNs,NVS_READWRITE,&h)!=ESP_OK) return false;
    auto rc=nvs_set_blob(h,kKey,&s,sizeof(s));
    if (rc==ESP_OK) rc=nvs_commit(h);
    nvs_close(h);
    if (rc!=ESP_OK) return false;
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        config=s;
        auto previous=sample;
        sample=Snapshot{};
        sample.revision=previous.revision+1;
        sample.applied_revision=previous.applied_revision;
        sample.boot_rc=previous.boot_rc;
        sample.boot_resolution=previous.boot_resolution;
        sample.resolution_width=previous.resolution_width;
        sample.resolution_default=previous.resolution_default;
        sample.vga_supported=previous.vga_supported; sample.qvga_supported=previous.qvga_supported;
        const int requested_width=s.resolution ? s.resolution : previous.resolution_default;
        sample.resolution_rc=requested_width && requested_width!=previous.resolution_width ? -EAGAIN : 0;
    }
    next_ms.store(0);
    stackchan_nvs_commit_observer();
    return true;
}
bool BeforeCameraBuffers(int fd) {
    const auto s=GetSettings();
    int rc=0;
    std::recursive_mutex mutex;
    GC0308_Control control(fd,mutex);
    GC0308_Control::Format fmt{};
    const int default_width=control.GetFormat(fmt)==0 ? fmt.width : 0;
    if (s.resolution) {
        rc=control.SelectResolutionBeforeBuffers(s.resolution==640 ? GC0308_Control::Resolution::VGA : GC0308_Control::Resolution::QVGA);
        if (rc) ESP_LOGW(kTag,"[SENSOR] boot resolution=%d rc=%d",s.resolution,rc);
    }
    const int actual_width=rc!=GC0308_Control::kUnsafeFormat && control.GetFormat(fmt)==0 ? fmt.width : 0;
    std::lock_guard<std::mutex> lock(state_mutex);
    sample.boot_rc=rc; sample.boot_resolution=s.resolution;
    sample.resolution_default=default_width;
    sample.resolution_width=actual_width;
    sample.resolution_rc=rc;
    return rc != GC0308_Control::kUnsafeFormat;
}
void Poll() {
    if (!hal_bridge::is_xiaozhi_ready() || stackchan::low_battery::Active() || running.load(std::memory_order_acquire)) return;
    Load();
    auto* camera=hal_bridge::board_get_camera();
    const bool recover=hal_bridge::is_xiaozhi_idle() && camera && camera->RecoveryPending();
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        if (!recover && !config.ltr_enabled && !config.camera_monitor &&
            sample.revision==handled_revision.load() &&
            (!sample.resolution_rc || sample.revision==failed_resolution_revision.load())) return;
    }
    const auto now=Now();
    if (now<next_ms.load()) return;
    next_ms.store(now+kSampleMs);
    bool expected=false;
    if (!running.compare_exchange_strong(expected,true)) return;
    if (xTaskCreateWithCaps(Worker,"sensor_sample",6144,nullptr,1,nullptr,
                           MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT)!=pdPASS) {
        {
            std::lock_guard<std::mutex> lock(state_mutex);
            sample.ltr_rc=sample.camera_rc=sample.apply_rc=-ENOMEM;
        }
        running.store(false);
        next_ms.store(now+30000);
    }
}
void NoteVision(uint32_t frame, int64_t capture_ms, bool valid, bool face, bool body) {
    std::unique_lock<std::mutex> lock(state_mutex,std::try_to_lock);
    if (!lock.owns_lock() || (!config.camera_monitor && !config.ltr_enabled)) return;
    sample.frame=frame; sample.vision_capture_ms=capture_ms; sample.vision_ms=Now();
    sample.vision_valid=valid; sample.face=face; sample.body=body;
}
}
