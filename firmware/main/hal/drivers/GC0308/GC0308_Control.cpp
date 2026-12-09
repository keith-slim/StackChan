#include "GC0308_Control.h"
#include "esp_video_ioctl.h"
#include <cerrno>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <sys/ioctl.h>

namespace {
constexpr uint8_t kPage = 0xfe;
constexpr uint8_t kAec = 0xd2;
constexpr uint8_t kAecEnable = 0x80;
constexpr uint8_t kTarget = 0xd3;
constexpr uint8_t kAverage = 0xd4;
constexpr uint8_t kExposureHigh = 0x03;
constexpr uint8_t kExposureLow = 0x04;
constexpr uint8_t kGain = 0x50;
constexpr uint8_t kPreLimit = 0xef;
constexpr uint8_t kPostLimit = 0xee;

int Ioctl(int fd, unsigned long request, void* data) {
    if (fd < 0) return -EBADF;
    errno = 0;
    return ioctl(fd, request, data) == 0 ? 0 : -(errno ? errno : EIO);
}
}

int GC0308_Control::SensorIoctl(bool write, uint32_t id, void* data, uint32_t size) {
    struct v4l2_ext_control control{};
    control.id = id;
    control.p_u8 = static_cast<uint8_t*>(data);
    control.size = size;
    struct v4l2_ext_controls controls{};
    controls.ctrl_class = V4L2_CTRL_CLASS_ESP_CAM_IOCTL;
    controls.count = 1;
    controls.controls = &control;
    return Ioctl(fd_, write ? VIDIOC_S_EXT_CTRLS : VIDIOC_G_EXT_CTRLS, &controls);
}

int GC0308_Control::VerifySensor() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    esp_cam_sensor_id_t id{};
    int rc = SensorIoctl(false, ESP_CAM_SENSOR_IOC_G_CHIP_ID, &id, sizeof(id));
    verified_ = rc == 0 && id.pid == 0x9b;
    return rc ? rc : (verified_ ? 0 : -ENODEV);
}

int GC0308_Control::ReadRaw(uint8_t reg, uint8_t& value) {
    esp_cam_sensor_reg_val_t data{};
    data.regaddr = reg;
    int rc = SensorIoctl(false, ESP_CAM_SENSOR_IOC_G_REG, &data, sizeof(data));
    if (!rc) value = static_cast<uint8_t>(data.value);
    return rc;
}

int GC0308_Control::WriteRaw(uint8_t reg, uint8_t value) {
    esp_cam_sensor_reg_val_t data{};
    data.regaddr = reg;
    data.value = value;
    return SensorIoctl(true, ESP_CAM_SENSOR_IOC_S_REG, &data, sizeof(data));
}

int GC0308_Control::PageZero() {
    if (!verified_) {
        int rc = VerifySensor();
        if (rc) return rc;
    }
    return WriteRaw(kPage, 0);
}

int GC0308_Control::ReadPageZero(uint8_t reg, uint8_t& value) {
    int rc = PageZero();
    return rc ? rc : ReadRaw(reg, value);
}

int GC0308_Control::UpdateBits(uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t previous;
    int rc = ReadPageZero(reg, previous);
    if (rc) return rc;
    uint8_t next = static_cast<uint8_t>((previous & ~mask) | (value & mask));
    return next == previous ? 0 : WriteRaw(reg, next);
}

int GC0308_Control::ReadRegister(uint8_t reg, uint8_t& value) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return ReadPageZero(reg, value);
}
int GC0308_Control::GetAverageLuma(uint8_t& value) {
    return ReadRegister(kAverage, value);
}
int GC0308_Control::GetTargetLuma(uint8_t& value) {
    return ReadRegister(kTarget, value);
}
int GC0308_Control::SetTargetLuma(uint8_t value) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return UpdateBits(kTarget, 0xff, value);
}
int GC0308_Control::GetAutoExposure(bool& enabled) {
    uint8_t mode;
    int rc = ReadRegister(kAec, mode);
    if (!rc) enabled = (mode & kAecEnable) != 0;
    return rc;
}
int GC0308_Control::SetAutoExposure(bool enabled) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return UpdateBits(kAec, kAecEnable, enabled ? kAecEnable : 0);
}
int GC0308_Control::GetGlobalGain(uint8_t& value) {
    uint8_t raw;
    int rc = ReadRegister(kGain, raw);
    if (!rc) value = raw & 0x3f;
    return rc;
}
int GC0308_Control::SetGlobalGain(uint8_t value) {
    if (value > 0x3f) return -EINVAL;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return UpdateBits(kGain, 0x3f, value);
}
int GC0308_Control::GetGainLimits(uint8_t& pre, uint8_t& post) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    uint8_t p, q;
    int rc = ReadPageZero(kPreLimit, p);
    if (!rc) rc = ReadRaw(kPostLimit, q);
    if (!rc) { pre = p; post = q; }
    return rc;
}
int GC0308_Control::SetGainLimits(uint8_t pre, uint8_t post) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    uint8_t old_pre, old_post;
    int rc = GetGainLimits(old_pre, old_post);
    if (rc) return rc;
    if (pre != old_pre && (rc = WriteRaw(kPreLimit, pre))) return rc;
    if (post != old_post && (rc = WriteRaw(kPostLimit, post))) {
        if (pre != old_pre && WriteRaw(kPreLimit, old_pre)) return -EIO;
        return rc;
    }
    return 0;
}
int GC0308_Control::GetExposureLines(uint16_t& lines) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    int rc = PageZero();
    if (rc) return rc;
    // AEC can update exposure while reading. Reject unstable high bytes.
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint8_t hi, lo, check;
        if ((rc = ReadRaw(kExposureHigh, hi)) ||
            (rc = ReadRaw(kExposureLow, lo)) ||
            (rc = ReadRaw(kExposureHigh, check))) return rc;
        if ((hi & 0x0f) == (check & 0x0f)) {
            lines = static_cast<uint16_t>(((hi & 0x0f) << 8) | lo);
            return 0;
        }
    }
    return -EAGAIN;
}
int GC0308_Control::SetExposureLines(uint16_t lines) {
    if (lines == 0 || lines > 0x0fff) return -EINVAL;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    bool automatic;
    int rc = GetAutoExposure(automatic);
    if (rc) return rc;
    if (automatic) return -EBUSY;
    uint8_t old_hi, old_lo;
    if ((rc = ReadRaw(kExposureHigh, old_hi)) ||
        (rc = ReadRaw(kExposureLow, old_lo))) return rc;
    const uint8_t hi = static_cast<uint8_t>((old_hi & 0xf0) | (lines >> 8));
    const uint8_t lo = static_cast<uint8_t>(lines);
    if (hi != old_hi && (rc = WriteRaw(kExposureHigh, hi))) return rc;
    if (lo != old_lo && (rc = WriteRaw(kExposureLow, lo))) {
        if (hi != old_hi && WriteRaw(kExposureHigh, old_hi)) return -EIO;
        return rc;
    }
    return 0;
}
int GC0308_Control::ReadSettings(Settings& settings) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    Settings value;
    int rc;
    if ((rc = GetAutoExposure(value.auto_exposure)) ||
        (rc = GetTargetLuma(value.target_y)) ||
        (rc = GetGlobalGain(value.global_gain)) ||
        (rc = GetGainLimits(value.pre_gain_limit, value.post_gain_limit)) ||
        (rc = GetExposureLines(value.exposure_lines))) return rc;
    settings = value;
    return 0;
}
int GC0308_Control::RestoreSettings(const Settings& settings) {
    if (settings.global_gain > 0x3f ||
        (!settings.auto_exposure && (settings.exposure_lines == 0 || settings.exposure_lines > 0x0fff)))
        return -EINVAL;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    int rc;
    if ((rc = SetTargetLuma(settings.target_y)) ||
        (rc = SetGlobalGain(settings.global_gain)) ||
        (rc = SetGainLimits(settings.pre_gain_limit, settings.post_gain_limit))) return rc;
    if ((rc = SetAutoExposure(settings.auto_exposure))) return rc;
    // When AEC is enabled, exposure is dynamic and must not be restored manually.
    return settings.auto_exposure ? 0 : SetExposureLines(settings.exposure_lines);
}

namespace {
int GetNativeFormat(int fd, esp_cam_sensor_format_t& format) {
    esp_cam_sensor_format_t value{};
    const int rc = Ioctl(fd, VIDIOC_G_SENSOR_FMT, &value);
    if (!rc) format = value;
    return rc;
}
int EnumerateNativeFormat(int fd, uint32_t index, esp_cam_sensor_format_t& format) {
    struct v4l2_sensor_format_enum entry{};
    entry.index = index;
    const int rc = Ioctl(fd, VIDIOC_ENUM_SENSOR_FMT, &entry);
    if (!rc) format = entry.format;
    return rc;
}
GC0308_Control::Format DescribeFormat(const esp_cam_sensor_format_t& format) {
    return {format.width, format.height, format.fps,
            static_cast<int>(format.format), static_cast<int>(format.port), format.xclk};
}
}
int GC0308_Control::GetFormat(Format& format) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    esp_cam_sensor_format_t value{};
    const int rc = GetNativeFormat(fd_, value);
    if (!rc) format = DescribeFormat(value);
    return rc;
}
int GC0308_Control::EnumerateFormat(uint32_t index, Format& format) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    esp_cam_sensor_format_t value{};
    const int rc = EnumerateNativeFormat(fd_, index, value);
    if (!rc) format = DescribeFormat(value);
    return rc;
}
int GC0308_Control::NormalizeColorModeBeforeBuffers() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    esp_cam_sensor_format_t fmt{};
    int rc = GetNativeFormat(fd_, fmt);
    if (rc) return rc;
    // The sensor table programs UYVY=0xa0 or YUYV=0xa2 (page 0, 0x24).
    // Do not guess from the capture FOURCC: the sensor and capture formats
    // can differ when the driver performs conversion.
    uint8_t expected = 0;
    if (fmt.format == ESP_CAM_SENSOR_PIXFORMAT_YUV422_UYVY) expected = 0xa0;
    else if (fmt.format == ESP_CAM_SENSOR_PIXFORMAT_YUV422_YUYV) expected = 0xa2;
    else return 0;
    uint8_t output=0, awb=0, r=0, g=0, b=0;
    if ((rc=ReadPageZero(0x24,output))) return rc;
    bool output_fixed = output != expected;
    if (output_fixed) {
        uint8_t actual=0;
        if ((rc=WriteRaw(0x24,expected)) || (rc=ReadRaw(0x24,actual))) return rc;
        if (actual != expected) return -EIO;
    }

    // The Espressif QVGA table writes the page-1 subsampling controls;
    // the VGA table relies on their reset values. Restore only the documented
    // OUT module defaults (GC0308 datasheet p.28), never copy QVGA Bayer state.
    // Leave the QVGA table and all unrelated/reserved registers unchanged.
    static constexpr uint8_t vga_defaults[] = {0x82,0x03,0x03,0,0,0,0};
    uint8_t before[sizeof(vga_defaults)]{};
    unsigned sub_fixed=0;
    if ((rc=WriteRaw(kPage,1))) {
        WriteRaw(kPage,0);
        return rc;
    }
    for (unsigned i=0;i<sizeof(vga_defaults);++i) {
        const auto reg=static_cast<uint8_t>(0x53+i);
        if ((rc=ReadRaw(reg,before[i]))) break;
        // Preserve reserved bits in the 2-bit sub_mode and 6-bit row/column
        // controls. Only the documented writable bits participate in readback.
        const uint8_t mask=i<2 ? 0xff : i==2 ? 0x03 : 0x3f;
        if (fmt.width!=640 || fmt.height!=480 ||
            (before[i]&mask)==(vga_defaults[i]&mask)) continue;
        const auto wanted=static_cast<uint8_t>((before[i]&~mask)|(vga_defaults[i]&mask));
        uint8_t actual=0;
        if ((rc=WriteRaw(reg,wanted)) || (rc=ReadRaw(reg,actual))) break;
        if ((actual&mask)!=(wanted&mask)) { rc=-EIO; break; }
        ++sub_fixed;
    }
    const int page_rc=WriteRaw(kPage,0);
    if (rc || page_rc) return rc ? rc : page_rc;

    // Diagnostics only; do not force a manual WB or alter exposure/gain.
    const int wb_rc = ReadRaw(0x22,awb) || ReadRaw(0x5a,r) ||
                      ReadRaw(0x5b,g) || ReadRaw(0x5c,b) ? -EIO : 0;
    ESP_LOGI("GC0308", "[SENSOR] mode=%dx%d fmt=%02x>%02x sub=%02x/%02x/%02x fix=%u/%u awb=%02x rgb=%02x/%02x/%02x wb_rc=%d",
             fmt.width,fmt.height,unsigned(output),unsigned(expected),
             unsigned(before[0]),unsigned(before[1]),unsigned(before[2]),
             unsigned(output_fixed),sub_fixed,unsigned(awb),unsigned(r),unsigned(g),unsigned(b),wb_rc);
    return 0;
}

int GC0308_Control::SelectResolutionBeforeBuffers(Resolution resolution) {
    if (resolution != Resolution::QVGA && resolution != Resolution::VGA) return -EINVAL;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    int rc = VerifySensor();
    if (rc) return rc;
    esp_cam_sensor_format_t current{};
    if ((rc = GetNativeFormat(fd_, current))) return rc;
    const int width = resolution == Resolution::VGA ? 640 : 320;
    const int height = resolution == Resolution::VGA ? 480 : 240;
    if (current.width == width && current.height == height) return NormalizeColorModeBeforeBuffers();
    for (uint32_t index = 0; index < 32; ++index) {
        esp_cam_sensor_format_t candidate{};
        rc = EnumerateNativeFormat(fd_, index, candidate);
        if (rc) return rc == -EINVAL ? -ENOTSUP : rc;
        if (candidate.width != width || candidate.height != height ||
            candidate.format != current.format || candidate.port != current.port ||
            candidate.xclk != current.xclk) continue;
        // The official API refuses allocated buffers. This entry point is
        // only called before buffer setup; never free another owner's buffers.
        // The vendor table begins FE=80, FE=00 with no explicit delay.
        // Let the sensor complete a soft reset before programming that table
        // (the vendor's own soft-reset helper waits 5ms).
        const auto reset = [&]() -> int {
            int err=PageZero();
            if (!err) err=WriteRaw(kPage,0x80);
            if (!err) {
                vTaskDelay(pdMS_TO_TICKS(5)+1);
                err=PageZero();
            }
            return err;
        };
        rc=reset();
        if (!rc) rc=Ioctl(fd_, VIDIOC_S_SENSOR_FMT, &candidate);
        esp_cam_sensor_format_t actual{};
        if (!rc) {
            rc=GetNativeFormat(fd_, actual);
            if (!rc && actual.width==width && actual.height==height &&
                actual.format==candidate.format && actual.port==candidate.port) {
                rc=NormalizeColorModeBeforeBuffers();
                if (!rc) return 0;
            } else if (!rc) rc=-EIO;
        }
        // A failed sensor write can leave some registers programmed.
        // Restore the complete original mode, not just the metadata.
        if (reset() || Ioctl(fd_,VIDIOC_S_SENSOR_FMT,&current) || GetNativeFormat(fd_, actual) ||
            actual.width!=current.width || actual.height!=current.height ||
            actual.format!=current.format || actual.port!=current.port ||
            NormalizeColorModeBeforeBuffers()) return kUnsafeFormat;
        return rc;
    }
    return -ENOTSUP;
}
