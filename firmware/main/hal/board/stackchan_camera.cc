#include "stackchan_camera.h"
#include "perception_capture_policy.h"
#include "assets/assets.h"
#include "hal_bridge.h"
#include <hal/drivers/GC0308/GC0308_Control.h>
#include <cerrno>
#include <stackchan/events/core/controller_events.h>
#include <stackchan/port_stage1/port_stage1.h>
#include <stackchan/config/low_battery.h>
#include <esp_timer.h>
#include <cstring>

namespace {
using namespace stackchan::events;
bool AcquireCamera(ResourceLease& lease) {
    return stackchan::stage1::ManagedEvents().AcquireService(
        lease, ServiceOwner::Camera, Mask(Resource::Camera));
}
}

bool StackChanCamera::Capture()
{
    std::unique_lock<std::mutex> exclusive;
    if (storage_mutex_) exclusive = std::unique_lock<std::mutex>(*storage_mutex_);
    std::lock_guard<std::recursive_mutex> frame_lock(capture_mutex_);
    stackchan::events::ResourceLease lease;
    if (!AcquireCamera(lease)) return false;
    hal_bridge::app_play_sound(OGG_CAMERA_SHUTTER);
    return EspVideo::Capture();
}

bool StackChanCamera::StreamCaptures()
{
    std::unique_lock<std::mutex> exclusive;
    // LAN callers already hold the frame lock while encoding. Never block
    // on storage here: another capture may own storage and await the frame.
    if (storage_mutex_) {
        exclusive = std::unique_lock<std::mutex>(*storage_mutex_, std::try_to_lock);
        if (!exclusive.owns_lock()) return false;
    }
    std::unique_lock<std::recursive_mutex> frame_lock(capture_mutex_, std::try_to_lock);
    if (!frame_lock.owns_lock()) return false;
    stackchan::events::ResourceLease lease;
    if (!AcquireCamera(lease)) return false;
    return CaptureFrame(false, 0);
}

bool StackChanCamera::CaptureForPerception(const std::function<bool()>& process, const char* failure, CaptureTiming* timing,
                                           bool preserve_frame, int64_t previous_capture_us)
{
    if (timing) *timing = {};
    auto stage_started = esp_timer_get_time();
    // Only collect timestamps while locked; the caller logs after release.
    const auto lap = [&] {
        const auto now = esp_timer_get_time();
        const auto ms = static_cast<unsigned long>((now - stage_started) / 1000);
        stage_started = now;
        return ms;
    };
    std::unique_lock<std::mutex> exclusive;
    if (storage_mutex_) exclusive = std::unique_lock<std::mutex>(*storage_mutex_);
    if (timing) timing->sd_ms = lap();
    std::lock_guard<std::recursive_mutex> frame_lock(capture_mutex_);
    if (timing) timing->lock_ms = lap();
    stackchan::events::ResourceLease lease;
    const bool acquired = AcquireCamera(lease);
    if (timing) timing->lease_ms = lap();
    if (!acquired) {
        if (timing) timing->result = "camera_lease";
        return false;
    }
    // RAW tracking takes ownership of its captured buffer. Preserve the
    // previous camera frame for ordinary Capture/Explain and LAN users.
    // This guard is destroyed before the camera/storage locks are released,
    // including on a failed capture that allocated a partial frame.
    struct FrameRestore {
        FrameBuffer& current;
        const bool enabled;
        FrameBuffer saved;
        FrameRestore(FrameBuffer& frame, bool preserve)
            : current(frame), enabled(preserve), saved(preserve ? frame : FrameBuffer{})
        {
            if (enabled) {
                current.data = nullptr;
                current.len = 0;
                current.format = 0;
                // Keep width/height: CaptureFrame uses the configured size.
            }
        }
        ~FrameRestore()
        {
            if (enabled) {
                if (current.data) heap_caps_free(current.data);
                current = saved;
            }
        }
    } restore(frame_, preserve_frame);
    const auto capture_started = esp_timer_get_time();
    const auto plan = stackchan::perception_capture::Choose(capture_started,
        preserve_frame ? previous_capture_us : -1);
    if (timing) {
        timing->capture_started_us = capture_started;
        timing->image_started_us = plan.image_started_us;
        timing->discarded_frames = static_cast<unsigned>(plan.discard);
    }
    const bool captured = CaptureFrame(false, plan.discard);
    if (timing) timing->capture_ms = lap();
    if (!captured) {
        if (timing) timing->result = "capture";
        return false;
    }
    const bool ok = process();
    if (timing) {
        const auto elapsed = lap();
        if (std::strcmp(failure, "jpeg") == 0) timing->jpeg_ms = elapsed;
        else timing->copy_ms = elapsed;
        timing->result = ok ? "ok" : failure;
    }
    return ok;
}

bool StackChanCamera::CaptureJpeg(uint8_t** jpeg, size_t* jpeg_size, uint8_t quality, CaptureTiming* timing)
{
    if (!jpeg || !jpeg_size) {
        if (timing) { *timing = {}; timing->result = "arguments"; }
        return false;
    }
    *jpeg = nullptr;
    *jpeg_size = 0;
    const bool encoded = CaptureForPerception([&] {
        return image_to_jpeg(frame_.data, frame_.len, frame_.width, frame_.height, frame_.format, quality, jpeg, jpeg_size);
    }, "jpeg", timing);
    if (timing && encoded && (!*jpeg || !*jpeg_size)) timing->result = "jpeg";
    return encoded;
}

bool StackChanCamera::CaptureRaw(RawFrame& raw, CaptureTiming* timing, int64_t previous_capture_us)
{
    raw = RawFrame{};
    return CaptureForPerception([&] {
        if (!frame_.data || !frame_.len || frame_.len > 1024 * 1024) return false;
        raw.size = frame_.len;
        raw.width = frame_.width;
        raw.height = frame_.height;
        raw.format = static_cast<uint32_t>(frame_.format);
        // Transfer the PSRAM allocation made by CaptureFrame, not its pixels.
        // FrameRestore will restore the preceding camera frame after this.
        raw.data.reset(frame_.data);
        frame_.data = nullptr;
        return true;
    }, "raw_transfer", timing, true, previous_capture_us);
}

int StackChanCamera::RecoverIfIdle() {
    if (!RecoveryPending()) return 0;
    if (!hal_bridge::is_xiaozhi_idle() || stackchan::low_battery::Active()) return -EAGAIN;
    std::unique_lock<std::mutex> storage;
    if (storage_mutex_) {
        storage=std::unique_lock<std::mutex>(*storage_mutex_,std::try_to_lock);
        if (!storage.owns_lock()) return -EBUSY;
    }
    std::unique_lock<std::recursive_mutex> frame_lock(capture_mutex_,std::try_to_lock);
    if (!frame_lock.owns_lock()) return -EBUSY;
    stackchan::events::ResourceLease lease;
    if (!AcquireCamera(lease)) return -EBUSY;
    if (!hal_bridge::is_xiaozhi_idle() || stackchan::low_battery::Active()) return -EAGAIN;
    if (!RecoveryPending()) return 0;
    stackchan::stage1::InvalidatePerception();
    return RecoverCapture();
}

int StackChanCamera::WithSensorControl(const std::function<int(GC0308_Control&)>& operation) {
    std::unique_lock<std::mutex> storage;
    if (storage_mutex_) {
        storage=std::unique_lock<std::mutex>(*storage_mutex_,std::try_to_lock);
        if (!storage.owns_lock()) return -EBUSY;
    }
    std::unique_lock<std::recursive_mutex> frame_lock(capture_mutex_,std::try_to_lock);
    if (!frame_lock.owns_lock()) return -EBUSY;
    stackchan::events::ResourceLease lease;
    if (!AcquireCamera(lease)) return -EBUSY;
    if (VideoFd()<0) return -ENODEV;
    GC0308_Control control(VideoFd(),capture_mutex_);
    const int rc=control.VerifySensor();
    return rc ? rc : operation(control);
}

int StackChanCamera::SetResolutionLocked(GC0308_Control& control, int width) {
    if (width != 320 && width != 640) return -EINVAL;
    if (!hal_bridge::is_xiaozhi_idle() || stackchan::low_battery::Active()) return -EAGAIN;
    const int height = width == 640 ? 480 : 240;
    GC0308_Control::Format current{};
    int rc = control.GetFormat(current);
    if (rc) return rc;
    if (current.width == width && current.height == height) return 0;
    bool supported = false;
    for (uint32_t i = 0; i < 32; ++i) {
        GC0308_Control::Format candidate{};
        if (control.EnumerateFormat(i, candidate)) break;
        if (candidate.width == width && candidate.height == height &&
            candidate.format == current.format && candidate.port == current.port &&
            candidate.xclk == current.xclk) { supported = true; break; }
    }
    if (!supported) return -ENOTSUP;

    // A sensor mode table rewrites these settings. Preserve the actual
    // controls, including AEC and the board's mirror/flip configuration.
    GC0308_Control::Settings saved{};
    uint8_t orientation = 0;
    if ((rc = control.ReadSettings(saved)) || (rc = control.ReadRegister(0x14, orientation))) return rc;
    if (!hal_bridge::is_xiaozhi_idle() || stackchan::low_battery::Active()) return -EAGAIN;
    stackchan::stage1::InvalidatePerception();
    return ReconfigureCapture(width, height,
        [&] {
            return control.SelectResolutionBeforeBuffers(width == 640 ?
                GC0308_Control::Resolution::VGA : GC0308_Control::Resolution::QVGA);
        },
        [&] {
            const int result = control.RestoreSettings(saved);
            if (result) return result;
            if (!SetHMirror((orientation & 1) != 0) || !SetVFlip((orientation & 2) != 0)) return -EIO;
            // Apply after capture format and orientation restore. The helper
            // checks the actual mode, including the rollback path.
            // A CFA diagnostic error is not a reason to disable capture.
            (void)control.RestoreVgaCfaBeforeBuffers();
            return 0;
        });
}
