#pragma once
#include <cstdint>
namespace stackchan::stage1::sensors {
// Versioned NVS record: fixed-width fields, no pointer/boolean padding.
struct Settings {
    int32_t ltr_enabled = 0, camera_monitor = 0, log_enabled = 0, log_seconds = 60;
    int32_t als_gain = 1, als_ms = 100, proximity_threshold = 500;
    int32_t resolution = 0; // 0=driver default, 320=QVGA, 640=VGA
    int32_t camera_override = 0, target_y = 72, auto_exposure = 1;
    int32_t exposure_lines = 300, global_gain = 20, pre_limit = 64, post_limit = 160;
};
struct Snapshot {
    int64_t sampled_ms = 0, vision_ms = 0, vision_capture_ms = 0;
    uint32_t frame = 0;
    int ltr_rc = -1, camera_rc = -1, apply_rc = -1, boot_rc = 0;
    int ch0 = -1, ch1 = -1, proximity = -1, saturated = -1, near = -1;
    int als_gain = -1, als_ms = -1, als_status = -1;
    double lux = -1;
    int width = 0, height = 0, fps = 0, format = -1, vga_supported = -1, qvga_supported = -1;
    int luma = -1, target = -1, aec = -1, exposure = -1, gain = -1;
    int pre_gain = -1, post_gain = -1, pre_limit = -1, post_limit = -1;
    int face = -1, body = -1, vision_valid = -1;
    int applied_revision = 0, revision = 0, boot_resolution = 0;
    int resolution_width = 0, resolution_default = 0, resolution_rc = 0;
};
bool Valid(const Settings& settings);
Settings GetSettings();
bool Save(const Settings& settings);
Snapshot Read();
bool BeforeCameraBuffers(int fd);
void Poll();
void NoteVision(uint32_t frame, int64_t capture_ms, bool valid, bool face, bool body);
}
