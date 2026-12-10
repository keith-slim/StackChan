#pragma once
#include "stackchan_camera.h"
#include "perception_capture_prefetch.h"
#include "perception_capture_policy.h"
#include "perception_mjpeg_encoder.h"
#include "perception_retry_wait.h"
#include "rtp_pacer.h"
#include "perception_transport_policy.h"
#include "perception_vision.h"
#include <stackchan/port_stage1/perception_test.h>
#include <atomic>
#include <device_state.h>
#include <stackchan/config/perception_rate.h>
#include <array>
#include <cstdint>
#include <string>

// Conversation-scoped RTP/UDP transport. Only the perception worker owns the
// nonblocking datagram socket; there is no TCP handshake or extra RX task.
class PerceptionStream {
public:
    static constexpr int IdlePollIntervalMs = 250;
    struct Context {
        unsigned long frame = 0;
        int64_t started_us = 0;
        uint32_t generation = 0;
        DeviceState state{};
        bool observe_only = false, was_searching = false, request_gaze = false;
        stackchan::stage1::DetectionTestConfig test{};
        int quality = 0;
        int64_t pose_us = -1;
        bool SamePolicy(const Context& other) const {
            return generation == other.generation && state == other.state &&
                observe_only == other.observe_only && was_searching == other.was_searching &&
                request_gaze == other.request_gaze && quality == other.quality && test.revision == other.test.revision;
        }
        StackChanCamera::CaptureTiming camera;
        int width = 0, height = 0;
        uint32_t format = 0;
    };
    struct Result { Context context; stackchan::perception::VisionObservation vision; };
    enum class SendResult { Prepared, Waiting, Sent, Dropped, CaptureFailed, Disconnected };
    ~PerceptionStream();
    bool Connected() const;
    bool Connect(const std::string& endpoint);
    void Close();
    uint32_t Session() const { return session_; }
    bool Due(int64_t now) const;
    void WaitForWork();
    bool Pending() const { return stage_ != stackchan::perception_transport::Stage::Empty; }
    // MJPEG stages return to the existing worker between capture/encode/send.
    SendResult Advance(StackChanCamera& camera, Context& context, const char* monitor, const char*& stop, const std::atomic<bool>& stop_requested);
    bool Take(Result& result);
    bool ReportDecision(const char* monitor);
    void RecordSend(const Context& context, SendResult result, const char* stop);
private:
    void Fail();
    // Bounded contexts, indexed by wire frame ID, never FIFO guesses.
    std::array<Context, stackchan::perception_rate::kContextCount> contexts_{};
    unsigned immediate_turns_ = 0;
    stackchan::perception_capture::LoanRetry loan_retry_;
    bool ReleaseLoan();
    int fd_ = -1;
    uint32_t session_ = 0, sequence_ = 0, timestamp_offset_ = 0;
    std::string last_monitor_;
    bool SendControl(const char* prefix, const char* monitor);
    int64_t last_capture_us_ = -1, next_connect_us_ = 0, tx_resume_us_ = 0;
    Context previous_capture_{}, prepared_{}, prefetch_policy_{};
    stackchan::perception_capture::Prefetch prefetch_;
    stackchan::rtp_jpeg::Frame prepared_jpeg_{};
    stackchan::perception_transport::Stage stage_ = stackchan::perception_transport::Stage::Empty;
    void ClearPrepared() {
        ReleaseLoan();
        prepared_ = {};
        prepared_jpeg_ = {};
        stage_ = stackchan::perception_transport::Stage::Empty;
    }
    stackchan::perception_transport::ReplyGate large_gate_{};
    stackchan::perception::RetryWait retry_wait_;
    stackchan::perception::RtpPacer pacer_;
    stackchan::perception::MjpegEncoder mjpeg_encoder_;
    // Either a scoped DVP loan or aligned copied PSRAM input. The loan
    // lasts only through JPEG; no camera/SD lock spans the encode.
    StackChanCamera::RawFrame mjpeg_raw_;
};
