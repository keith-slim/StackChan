#include "stackchan_camera.h"
#include "assets/assets.h"
#include "hal_bridge.h"
#include <stackchan/events/core/controller_events.h>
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

bool StackChanCamera::CaptureForPerception(const std::function<bool()>& process, const char* failure, CaptureTiming* timing)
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
    const bool captured = CaptureFrame(false, 1);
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

bool StackChanCamera::CaptureRaw(RawFrame& raw, CaptureTiming* timing)
{
    raw = RawFrame{};
    return CaptureForPerception([&] {
        if (!frame_.data || !frame_.len || frame_.len > 1024 * 1024) return false;
        raw.data.reset(static_cast<uint8_t*>(heap_caps_malloc(frame_.len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
        if (!raw.data) return false;
        std::memcpy(raw.data.get(), frame_.data, frame_.len);
        raw.size = frame_.len;
        raw.width = frame_.width;
        raw.height = frame_.height;
        raw.format = static_cast<uint32_t>(frame_.format);
        return true;
    }, "raw_copy", timing);
}
