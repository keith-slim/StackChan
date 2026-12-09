#include "stackchan_camera.h"
#include "perception_capture_policy.h"
#include "perception_transport_policy.h"
#include "assets/assets.h"
#include "hal_bridge.h"
#include <hal/drivers/GC0308/GC0308_Control.h>
#include <cerrno>
#include <stackchan/events/core/controller_events.h>
#include <stackchan/port_stage1/port_stage1.h>
#include <stackchan/config/low_battery.h>
#include <esp_timer.h>
#include <cstring>
#include <esp_log.h>
#include <algorithm>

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
    return CaptureModeChecked(true, 2);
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
    return CaptureModeChecked(false, 0);
}

// All externally visible capture paths enter here with the board's storage,
// frame and camera service ownership already held. Mode tables can reset
// orientation/CFA, so verify after STREAMON and before exposing any frame.
bool StackChanCamera::CaptureModeChecked(bool preview, int discard, CaptureTiming* timing,
                                         int64_t previous_capture_us, bool reuse_aligned_frame, BorrowedFrame* loan) {
    if (VideoFd() < 0 || CaptureRecoveryPending()) return false;
    const bool flush = image_mode_check_pending_;
    if (flush) {
        GC0308_Control control(VideoFd(), capture_mutex_);
        // CoreS3 tracking and preview share the unmirrored board orientation.
        const int rc = control.RestoreImageMode(false);
        if (rc) {
            // Keep the check pending; do not expose an unverified image.
            if (timing) timing->result = "image_mode";
            ESP_LOGW("StackChanCamera", "[SENSOR] image_mode first_frame deferred rc=%d", rc);
            return false;
        }
    }
    const auto now = esp_timer_get_time();
    int64_t image_started_us = now;
    if (loan) {
        // The driver's per-buffer QBUF bound, not the previous request, is
        // the freshness authority for a loan from a two-buffer queue.
        discard = 0;
    } else if (discard < 0) {
        const auto plan = stackchan::perception_capture::Choose(now,
            (flush || CaptureBufferCount() > 1) ? -1 : previous_capture_us,
            stackchan::perception_transport::AgeMs(frame_.width, frame_.height));
        // Two buffers can contain two old images. The copy fallback must
        // discard both before claiming the established request-time bound.
        discard = CaptureBufferCount() > 1 ? std::max(plan.discard, 2) : plan.discard;
        image_started_us = plan.image_started_us;
    }
    // Flush all queued frames plus one that may straddle the mode correction.
    // Keep this one-time flush pending until a complete capture succeeds.
    if (flush) discard = std::max(discard, CaptureBufferCount() > 1 ? 3 : 2);
    if (timing) {
        timing->capture_started_us = now;
        timing->image_started_us = image_started_us;
        timing->discarded_frames = static_cast<unsigned>(discard);
    }
    CaptureWindow window;
    const bool captured = loan
        ? BorrowCaptureFrame(discard, stackchan::perception_capture::kMaxPoseWindowUs, *loan, window)
        : CaptureFrame(preview, discard, reuse_aligned_frame, timing ? &window : nullptr);
    if (captured) {
        image_mode_check_pending_ = false;
        if (timing) {
            timing->queued_us = window.queued_us;
            timing->dequeued_us = window.dequeued_us;
            timing->requeued_us = window.requeued_us;
            timing->wait_us = window.wait_us;
            timing->buffer_us = window.buffer_us;
            if (loan) {
                timing->zero_copy = true;
                timing->discarded_frames = window.extra_discarded;
                timing->image_started_us = std::min(now, window.queued_us);
            }
            // Retain the established conservative image age. QBUF/DQBUF
            // measure driver transfer bounds, not sensor exposure.
        }
    }
    return captured;
}

bool StackChanCamera::CaptureForPerception(const std::function<bool()>& process, const char* failure, CaptureTiming* timing,
                                           RawFrame* reuse_frame, int64_t previous_capture_us, bool try_only, bool allow_borrow)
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
    if (storage_mutex_) {
        exclusive = std::unique_lock<std::mutex>(*storage_mutex_, std::defer_lock);
        if (try_only) {
            if (!exclusive.try_lock()) {
                if (timing) timing->result = "prefetch_busy";
                return false;
            }
        } else exclusive.lock();
    }
    if (timing) timing->sd_ms = lap();
    std::unique_lock<std::recursive_mutex> frame_lock(capture_mutex_, std::defer_lock);
    if (try_only) {
        if (!frame_lock.try_lock()) {
            if (timing) timing->result = "prefetch_busy";
            return false;
        }
    } else frame_lock.lock();
    if (timing) timing->lock_ms = lap();
    if (try_only && reuse_frame &&
        (reuse_frame->width != frame_.width || reuse_frame->height != frame_.height)) {
        if (timing) timing->result = "prefetch_busy";
        return false;
    }
    stackchan::events::ResourceLease lease;
    const bool acquired = AcquireCamera(lease);
    if (timing) timing->lease_ms = lap();
    if (!acquired) {
        if (timing) timing->result = try_only ? "prefetch_busy" : "camera_lease";
        return false;
    }
    const bool borrow = allow_borrow && !try_only && reuse_frame && CanBorrowCapture();
    if (borrow) *reuse_frame = RawFrame{};
    if (timing) timing->zero_copy = borrow; // also identify a failed loan attempt
    // Lend the streaming owner's spare allocation only while holding all
    // existing locks. The public camera/Explain frame is never overwritten.
    // CaptureFrame validates length/alignment before overwriting the spare.
    struct FrameRestore {
        FrameBuffer& current;
        const bool enabled;
        FrameBuffer saved;
        FrameRestore(FrameBuffer& frame, RawFrame* spare)
            : current(frame), enabled(spare != nullptr), saved(enabled ? frame : FrameBuffer{})
        {
            if (spare) {
                const bool compatible = spare->width == frame.width && spare->height == frame.height;
                current.data = compatible ? spare->data.release() : nullptr;
                current.len = current.data ? spare->size : 0;
                current.format = 0;
                *spare = RawFrame{};
                // Keep the configured width/height.
            }
        }
        ~FrameRestore()
        {
            if (enabled) {
                if (current.data) heap_caps_free(current.data);
                current = saved;
            }
        }
    } restore(frame_, borrow ? nullptr : reuse_frame);
    const bool captured = CaptureModeChecked(false, -1, timing,
        reuse_frame ? previous_capture_us : -1, reuse_frame && !borrow,
        borrow ? &reuse_frame->dma : nullptr);
    if (timing) timing->capture_ms = lap();
    if (!captured) {
        if (timing && std::strcmp(timing->result, "image_mode") != 0) timing->result = "capture";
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

bool StackChanCamera::CaptureRaw(RawFrame& raw, CaptureTiming* timing, int64_t previous_capture_us,
                                 bool try_only, bool allow_borrow)
{
    if (!raw.ReleaseBorrowed()) {
        raw = RawFrame{};
        if (timing) { *timing = {}; timing->result = "camera_qbuf"; }
        return false;
    }
    const bool ok = CaptureForPerception([&] {
        if (raw.HasBorrowed()) {
            raw.size = raw.dma.Size();
            raw.width = frame_.width;
            raw.height = frame_.height;
            raw.format = raw.dma.Format();
            return true;
        }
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
    }, "raw_transfer", timing, &raw, previous_capture_us, try_only, allow_borrow);
    if (!ok && !(try_only && timing && std::strcmp(timing->result,"prefetch_busy")==0)) raw = RawFrame{};
    return ok;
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
    if (CaptureBufferBorrowed()) return -EBUSY;
    stackchan::stage1::InvalidatePerception();
    const int rc = RecoverCapture();
    if (!rc) image_mode_check_pending_ = true;
    return rc;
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
    if (CaptureBufferBorrowed()) return -EBUSY;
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
    // controls, including AEC and vertical flip. Horizontal mirror is the
    // fixed board orientation, not a mode-table value to carry forward.
    GC0308_Control::Settings saved{};
    uint8_t orientation = 0;
    if ((rc = control.ReadSettings(saved)) || (rc = control.ReadRegister(0x14, orientation))) return rc;
    if (!hal_bridge::is_xiaozhi_idle() || stackchan::low_battery::Active()) return -EAGAIN;
    stackchan::stage1::InvalidatePerception();
    // Reconfiguration may also restart the original stream on rollback.
    image_mode_check_pending_ = true;
    return ReconfigureCapture(width, height,
        [&] {
            return control.SelectResolutionBeforeBuffers(width == 640 ?
                GC0308_Control::Resolution::VGA : GC0308_Control::Resolution::QVGA);
        },
        [&] {
            const int result = control.RestoreSettings(saved);
            if (result) return result;
            if (!SetVFlip((orientation & 2) != 0)) return -EIO;
            // STREAMON verification applies the fixed horizontal orientation
            // to either the new stream or a restored original stream.
            return 0;
        });
}
