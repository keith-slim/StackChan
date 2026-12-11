#pragma once
#include <cstdint>
#include <array>

namespace stackchan::stage1 {
struct DetectionTestConfig {
    // These nine bounded values fit in bytes; the RTP context ring is
    // on the existing PSRAM worker stack, so avoid storing nine ints.
    uint8_t mask=7, body_threshold=35, body_follow=50, face_threshold=55, face_follow=55;
    uint8_t nms=40, min_face=48, contact=22, away=28;
    uint32_t revision=0;
    // Stable NVS representation; revision is session-local, not persisted.
    using Stored = std::array<uint8_t,9>;
    constexpr Stored Values() const {
        return {mask,body_threshold,body_follow,face_threshold,face_follow,nms,min_face,contact,away};
    }
    static constexpr DetectionTestConfig FromValues(const Stored& v) {
        return {v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],0};
    }
    constexpr bool Body() const { return mask & 1; }
    constexpr bool Face() const { return mask & 2; }
    constexpr bool Gaze() const { return mask & 4; }
    constexpr bool Valid() const {
        return mask>=1 && mask<=7 && body_threshold>=1 && body_threshold<=100 &&
            body_follow>=1 && body_follow<=100 && face_threshold>=1 && face_threshold<=100 &&
            face_follow>=1 && face_follow<=100 && nms>=1 && nms<=100 &&
            min_face>=16 && min_face<=120 && contact>=1 && contact<=60 &&
            away>=1 && away<=90 && contact<away;
    }
};
enum class DetectionTestState : uint8_t { Idle, Starting, Running, Stopping };
constexpr uint32_t kDetectionTestLeaseMs=6000;
constexpr bool DetectionTestExpired(uint32_t now, uint32_t refreshed) {
    return now-refreshed>=kDetectionTestLeaseMs;
}
bool DetectionTestActive(); // worker, lock-free
bool DetectionTestBusy();
DetectionTestConfig GetDetectionTestConfig(); // short independent snapshot lock
// Web and owner calls below hold the existing LVGL lock.
bool CanStartDetectionTest();
DetectionTestState GetDetectionTestState();
uint32_t DetectionTestOwner();
bool StartDetectionTest(uint32_t client, const DetectionTestConfig& config);
bool UpdateDetectionTest(uint32_t client, const DetectionTestConfig& config);
bool SaveDetectionTestDraft(const DetectionTestConfig& config);
bool RefreshDetectionTest(uint32_t client);
bool StopDetectionTest(uint32_t client);
}
