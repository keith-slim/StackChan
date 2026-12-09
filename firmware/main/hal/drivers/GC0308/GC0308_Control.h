#pragma once

#include <cstdint>
#include <mutex>

// Non-owning extension of the already initialized GC0308 video driver.
// All results are 0 on success or negative errno on failure.
// Pass the camera owner's existing capture mutex; do not open a second fd.
class GC0308_Control {
public:
    enum class Resolution { QVGA, VGA };
    static constexpr int kUnsafeFormat = -10000; // mode rollback failed; do not stream
    // Only metadata crosses the public boundary. Vendor format descriptors
    // (including register table pointers) stay in the implementation file.
    struct Format {
        int width = 0, height = 0, fps = 0;
        int format = 0, port = 0, xclk = 0;
    };
    struct Settings {
        uint8_t target_y = 0;
        uint8_t global_gain = 0; // Q2.4, 0x10 = 1x
        uint8_t pre_gain_limit = 0;
        uint8_t post_gain_limit = 0;
        uint16_t exposure_lines = 0;
        bool auto_exposure = false;
    };

    GC0308_Control(int video_fd, std::recursive_mutex& camera_mutex)
        : fd_(video_fd), mutex_(camera_mutex) {}
    GC0308_Control(const GC0308_Control&) = delete;
    GC0308_Control& operator=(const GC0308_Control&) = delete;

    int VerifySensor();
    int ReadRegister(uint8_t reg, uint8_t& value); // Page 0 only
    // Page-0 diagnostics only; never change ISP, AWB, output or timing.
    struct ColorDiagnostics {
        uint8_t isp1=0, isp2=0, awb=0, output=0;
        uint8_t red=0, green=0, blue=0;
        uint8_t interpolation=0, edge=0, edge_gain=0;
        uint8_t meter_x=0, meter_y=0, orientation=0;
    };
    int ReadColorDiagnostics(ColorDiagnostics& value);
    // Restore only the VGA CFA sequence to the official mode-table value.
    // Call before streaming, under the existing camera ownership.
    // Diagnostic failure must not prevent normal capture initialization.
    int RestoreVgaCfaBeforeBuffers();
    int GetAverageLuma(uint8_t& value);
    int GetTargetLuma(uint8_t& value);
    int SetTargetLuma(uint8_t value);
    int GetAutoExposure(bool& enabled);
    int SetAutoExposure(bool enabled);
    int GetGlobalGain(uint8_t& value);
    int SetGlobalGain(uint8_t value);
    int GetGainLimits(uint8_t& pre, uint8_t& post);
    int SetGainLimits(uint8_t pre, uint8_t post);
    int GetExposureLines(uint16_t& lines);
    int SetExposureLines(uint16_t lines); // manual only; AEC must be disabled

    // Snapshot/restore the exposed controls, not every camera register.
    int ReadSettings(Settings& settings);
    int RestoreSettings(const Settings& settings);

    int GetFormat(Format& format);
    int EnumerateFormat(uint32_t index, Format& format);
    // Only before REQBUFS/STREAMON, with exclusive ownership. Never tears down
    // a running stream. Retains the current pixel format and DVP interface.
    int SelectResolutionBeforeBuffers(Resolution resolution);

private:
    int fd_;
    std::recursive_mutex& mutex_;
    bool verified_ = false;
    int SensorIoctl(bool write, uint32_t id, void* data, uint32_t size);
    int ReadRaw(uint8_t reg, uint8_t& value);
    int WriteRaw(uint8_t reg, uint8_t value);
    int PageZero();
    int ReadPageZero(uint8_t reg, uint8_t& value);
    int UpdateBits(uint8_t reg, uint8_t mask, uint8_t value);
};
