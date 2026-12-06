#pragma once
#include "stackchan_camera.h"
#include <hal/utils/local_network/avatar_socket.h>
#include <device_state.h>
#include <stackchan/config/perception_rate.h>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

// Conversation-scoped RAW transport; the existing bounded WebSocket adapter
// owns TCP framing, fragmentation, send deadlines and RX task lifetime.
class PerceptionStream {
public:
    static constexpr int IdlePollIntervalMs = 250;
    struct Context {
        unsigned long frame = 0;
        int64_t started_us = 0;
        uint32_t generation = 0;
        DeviceState state{};
        bool observe_only = false, was_searching = false, request_gaze = false;
        StackChanCamera::CaptureTiming camera;
        unsigned long send_ms = 0;
        size_t bytes = 0;
        int width = 0, height = 0;
        uint32_t format = 0;
    };
    struct Result { Context context; std::string json; };
    enum class SendResult { Sent, CaptureFailed, Disconnected };
    ~PerceptionStream();
    bool Connected() const;
    bool Connect(const std::string& endpoint);
    void Close();
    bool Due(int64_t now) const;
    SendResult CaptureAndSend(StackChanCamera& camera, Context& context, const char* monitor);
    bool Take(Result& result);
    bool ReportDecision(const char* monitor);
private:
    void Fail();
    // Bounded contexts, indexed by wire frame ID, never FIFO guesses.
    std::array<Context, stackchan::perception_rate::kContextCount> contexts_{};
    std::unique_ptr<local_network::AvatarSocket> socket_;
    std::mutex response_mutex_;
    std::string response_;
    int64_t last_capture_us_ = -1, next_connect_us_ = 0;
};
