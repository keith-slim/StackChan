#pragma once
#include "esp_video.h"
class GC0308_Control;
#include <mutex>
#include <functional>
#include <cstdint>
#include <memory>
#include <esp_heap_caps.h>

// EspVideo owns capture, format handling, preview, JPEG and HTTP upload.
// StackChan adds only its shutter sound and the existing LAN video interface.
class StackChanCamera : public EspVideo {
    std::mutex* storage_mutex_ = nullptr;
    // Access only under capture_mutex_; recheck after every stream restart.
    bool image_mode_check_pending_ = true;
public:
    using EspVideo::EspVideo;
    // Shared with CoreS3 SD operations so capture and storage cannot overlap.
    void SetStorageMutex(std::mutex* mutex) { storage_mutex_ = mutex; }

    bool Capture() override;
    bool StreamCaptures();
    int WithSensorControl(const std::function<int(GC0308_Control&)>& operation);
    bool RecoveryPending() const { return CaptureRecoveryPending(); }
    int RecoverIfIdle();
    // Only inside WithSensorControl, with storage/frame locks and camera lease.
    int SetResolutionLocked(GC0308_Control& control, int width);
    // Silent capture for the local perception worker. JPEG output is allocated
    // in PSRAM and must be released with heap_caps_free().
    struct CaptureTiming {
        unsigned long sd_ms = 0, lock_ms = 0, lease_ms = 0, capture_ms = 0, jpeg_ms = 0, copy_ms = 0;
        const char* result = "not_started";
        int64_t capture_started_us = -1, image_started_us = -1;
        // DVP transfer bounds (not the sensor exposure timestamp).
        int64_t queued_us = -1, dequeued_us = -1, requeued_us = -1;
        unsigned discarded_frames = 0;
        unsigned long wait_us = 0, buffer_us = 0;
        bool prefetched = false, zero_copy = false;
    };
    bool CaptureJpeg(uint8_t** jpeg, size_t* jpeg_size, uint8_t quality, CaptureTiming* timing = nullptr);

    struct RawFrame {
        std::unique_ptr<uint8_t, decltype(&heap_caps_free)> data{nullptr, &heap_caps_free};
        BorrowedFrame dma;
        bool HasBorrowed() const { return dma.Pixels() != nullptr; }
        const uint8_t* Pixels() const { return HasBorrowed() ? dma.Pixels() : data.get(); }
        bool ReleaseBorrowed() { return dma.Reset(); }
        size_t size = 0;
        int width = 0, height = 0;
        uint32_t format = 0;
    };
    // A previously returned raw frame may be passed back for exact-size
    // aligned storage reuse. Failure leaves raw empty except a skipped
    // try-only request (prefetch_busy), which preserves its spare.
    bool CaptureRaw(RawFrame& raw, CaptureTiming* timing = nullptr, int64_t previous_capture_us = -1,
                    bool try_only = false, bool allow_borrow = false);

    auto TryLockFrame()
    {
        return std::unique_lock<std::recursive_mutex>(capture_mutex_, std::try_to_lock);
    }
    const uint8_t* GetFrameData() const
    {
        return frame_.data;
    }
    size_t GetFrameSize() const
    {
        return frame_.len;
    }
    int GetFrameWidth() const
    {
        return frame_.width;
    }
    int GetFrameHeight() const
    {
        return frame_.height;
    }
    int GetFrameFormat() const
    {
        return frame_.format;
    }
private:
    // Negative discard selects the existing perception freshness policy.
    bool CaptureModeChecked(bool preview, int discard, CaptureTiming* timing = nullptr,
                             int64_t previous_capture_us = -1, bool reuse_aligned_frame = false,
                             BorrowedFrame* loan = nullptr);
    bool CaptureForPerception(const std::function<bool()>& process, const char* failure, CaptureTiming* timing,
                              RawFrame* reuse_frame = nullptr, int64_t previous_capture_us = -1,
                              bool try_only = false, bool allow_borrow = false);
};
