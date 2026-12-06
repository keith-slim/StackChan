#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

class StackChanCamera;
class StackChanAvatarDisplay;

// Keeps the real-time audio path limited to a bounded PSRAM copy. Xavier I/O,
// JPEG encoding and servo requests run in the PSRAM-backed conversation worker.
// A single short-lived PSRAM task overlaps the initial DOA request with vision.
class StackChanPerception {
public:
    StackChanPerception(StackChanCamera* camera, StackChanAvatarDisplay* display);
    ~StackChanPerception();

    void OnAudioInputFrame(const int16_t* samples, size_t frames, size_t channels, size_t microphone_channels);
    void OnWakeWordDetected();
    void OnConversationEnded();
    static std::string MonitorUrl();

private:
    enum class Gaze { Unknown, Contact, Away };
    struct VisionTiming;

    static constexpr size_t kSampleRate     = 16000;
    static constexpr size_t kRingFrames     = kSampleRate * 2;
    static constexpr size_t kSnapshotFrames = kSampleRate;

    static void WorkerEntry(void* context);
    void RunWorker(uint64_t snapshot_end);
    bool PostVision(const char* monitor, bool request_gaze, float& center_x, float& center_y, float& score,
                    float& face_height, float& body_target_x, float& body_target_y, float& body_score,
                    bool& valid_frame, Gaze& gaze, VisionTiming& timing);

    StackChanCamera* camera_ = nullptr;
    StackChanAvatarDisplay* display_ = nullptr;
    int16_t* audio_ring_     = nullptr;
    std::mutex audio_mutex_; // protects ring samples, never held by HTTP code
    std::atomic<uint64_t> written_frames_{0};
    std::mutex worker_mutex_;
    uint64_t snapshot_end_ = 0; // guarded by worker_mutex_
    bool worker_running_ = false;
    bool restart_requested_ = false;
    std::atomic<bool> stop_requested_{false};
};
