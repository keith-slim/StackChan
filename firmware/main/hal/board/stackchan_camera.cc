#include "stackchan_camera.h"
#include "assets/assets.h"
#include "hal_bridge.h"
#include <stackchan/events/core/controller_events.h>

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

bool StackChanCamera::CaptureJpeg(uint8_t** jpeg, size_t* jpeg_size, uint8_t quality)
{
    if (!jpeg || !jpeg_size) return false;
    *jpeg      = nullptr;
    *jpeg_size = 0;
    std::unique_lock<std::mutex> exclusive;
    if (storage_mutex_) exclusive = std::unique_lock<std::mutex>(*storage_mutex_);
    std::lock_guard<std::recursive_mutex> frame_lock(capture_mutex_);
    stackchan::events::ResourceLease lease;
    if (!AcquireCamera(lease)) return false;
    if (!CaptureFrame(false, 1)) return false;
    return image_to_jpeg(frame_.data, frame_.len, frame_.width, frame_.height, frame_.format, quality, jpeg, jpeg_size);
}
