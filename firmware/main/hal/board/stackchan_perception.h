#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

class StackChanCamera;
class StackChanAvatarDisplay;

// Keeps the real-time audio path limited to a bounded PSRAM copy. Xavier I/O,
// MJPEG transport and servo requests run in the PSRAM-backed conversation worker.
// A single short-lived PSRAM task overlaps the initial DOA request with vision.
class StackChanPerception {
public:
    StackChanPerception(StackChanCamera* camera, StackChanAvatarDisplay* display);
    ~StackChanPerception();

    void OnAudioInputFrame(const int16_t* samples, size_t frames, size_t channels, size_t microphone_channels);
    void OnWakeWordDetected();
    void OnConversationEnded();
    static std::string MonitorUrl();
    // Web owner only, without the LVGL lock. Read/write the server's normal policy.
    static bool NormalVisionConfig(const std::string& request, std::string& response);
    static bool StartTest();
    static void StopTest();
    static bool TestWorkerRunning();
    static bool WorkerRunning();

private:
    static constexpr size_t kSampleRate     = 16000;
    static constexpr size_t kRingFrames     = kSampleRate * 2;
    static constexpr size_t kSnapshotFrames = kSampleRate;

    static void WorkerEntry(void* context);
    bool StartWorkerLocked(bool test);
    void RunWorker(uint64_t snapshot_end, bool test);
    static StackChanPerception* instance_;

    StackChanCamera* camera_ = nullptr;
    StackChanAvatarDisplay* display_ = nullptr;
    int16_t* audio_ring_     = nullptr;
    std::mutex audio_mutex_; // protects ring samples, never held by HTTP code
    std::atomic<uint64_t> written_frames_{0};
    std::mutex worker_mutex_;
    uint64_t snapshot_end_ = 0; // guarded by worker_mutex_
    std::atomic<bool> worker_running_{false};
    std::atomic<bool> worker_test_{false};
    bool restart_requested_ = false;
    std::atomic<bool> stop_requested_{false};
};
