#include "perception_stream.h"
#include "board.h"
#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <stackchan/port_stage1/perception_mailbox.h>
#include <stackchan/services/settings/settings_manager.h>
#include <cstdio>
#include <utility>

namespace {
constexpr char kTag[] = "PerceptionStream";
constexpr int64_t kReconnectUs = 1000000;
constexpr size_t kResponseLimit = 128 * 1024;
constexpr uint32_t kSendTimeoutMs = 350;
}

PerceptionStream::~PerceptionStream() { Close(); }
bool PerceptionStream::Connected() const { return socket_ && socket_->IsConnected(); }

void PerceptionStream::Close()
{
    // Join the RX callback before destroying its response state.
    socket_.reset();
    contexts_ = {};
    std::lock_guard<std::mutex> lock(response_mutex_);
    response_.clear();
    last_capture_us_ = -1;
}

void PerceptionStream::Fail()
{
    Close();
    next_connect_us_ = esp_timer_get_time() + kReconnectUs;
}

bool PerceptionStream::Connect(const std::string& endpoint)
{
    if (Connected()) return true;
    if (esp_timer_get_time() < next_connect_us_) return false;
    Close();
    auto network = Board::GetInstance().GetNetwork();
    if (!network) { Fail(); return false; }
    std::string url = endpoint;
    if (url.compare(0, 7, "http://") == 0) url.replace(0, 7, "ws://");
    else if (url.compare(0, 8, "https://") == 0) url.replace(0, 8, "wss://");
    auto socket = std::make_unique<local_network::AvatarSocket>(*network, 4, kSendTimeoutMs);
    socket->OnData([this](const char* data, size_t size, bool binary) {
        if (binary || !data || !size || size > kResponseLimit) return;
        std::lock_guard<std::mutex> lock(response_mutex_);
        response_.assign(data, size);
    });
    const auto started = esp_timer_get_time();
    if (!socket->Connect(url.c_str())) {
        socket.reset();
        Fail();
        ESP_LOGW(kTag, "[TRACK_STREAM] connect failed elapsed_ms=%lu",
                 static_cast<unsigned long>((esp_timer_get_time() - started) / 1000));
        return false;
    }
    socket_ = std::move(socket);
    ESP_LOGI(kTag, "[TRACK_STREAM] connected elapsed_ms=%lu",
             static_cast<unsigned long>((esp_timer_get_time() - started) / 1000));
    return true;
}

bool PerceptionStream::Due(int64_t now) const {
    return stackchan::perception_rate::Due(now, last_capture_us_,
        stackchan::stage1::SettingsManager::PerceptionFps());
}

PerceptionStream::SendResult PerceptionStream::CaptureAndSend(StackChanCamera& camera, Context& context, const char* monitor)
{
    context.started_us = esp_timer_get_time();
    last_capture_us_ = context.started_us;
    StackChanCamera::RawFrame raw;
    if (!camera.CaptureRaw(raw, &context.camera)) return SendResult::CaptureFailed;
    context.bytes = raw.size;
    context.width = raw.width;
    context.height = raw.height;
    context.format = raw.format;
    if (!Connected()) { Fail(); return SendResult::Disconnected; }
    if (!stackchan::stage1::IsPerceptionFresh(static_cast<uint32_t>(esp_timer_get_time() / 1000),
                                             static_cast<uint32_t>(context.started_us / 1000))) {
        context.camera.result = "stale_capture";
        return SendResult::CaptureFailed;
    }
    char metadata[192];
    const int length = std::snprintf(metadata, sizeof(metadata), "%s,%d,%d,%lu,%d",
        monitor, raw.width, raw.height, static_cast<unsigned long>(raw.format), context.request_gaze ? 1 : 0);
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(metadata)) {
        context.camera.result = "metadata";
        return SendResult::CaptureFailed;
    }
    const auto started = esp_timer_get_time();
    // Independent PSRAM copy: network I/O never owns camera or SD locks.
    // A partial send invalidates the connection and its pending metadata.
    if (!socket_->Send(metadata) || !socket_->SendBinary(raw.data.get(), raw.size)) {
        context.send_ms = static_cast<unsigned long>((esp_timer_get_time() - started) / 1000);
        Fail();
        return SendResult::Disconnected;
    }
    context.send_ms = static_cast<unsigned long>((esp_timer_get_time() - started) / 1000);
    contexts_[context.frame % contexts_.size()] = context;
    return SendResult::Sent;
}

bool PerceptionStream::Take(Result& result)
{
    std::string json;
    {
        std::lock_guard<std::mutex> lock(response_mutex_);
        json.swap(response_);
    }
    if (json.empty()) return false;
    cJSON* root = cJSON_ParseWithLength(json.data(), json.size());
    const cJSON* frame = root ? cJSON_GetObjectItemCaseSensitive(root, "frame") : nullptr;
    const double number = cJSON_IsNumber(frame) ? frame->valuedouble : 0;
    const bool in_range = number >= 1 && number <= 4294967295.0;
    const auto id = in_range ? static_cast<unsigned long>(number) : 0UL;
    const bool valid = in_range && number == static_cast<double>(id);
    cJSON_Delete(root);
    if (!valid) return false;
    auto& context = contexts_[id % contexts_.size()];
    if (context.frame != id) return false;
    result.context = context;
    context.frame = 0;
    result.json = std::move(json);
    return true;
}

bool PerceptionStream::ReportDecision(const char* monitor)
{
    if (!Connected() || !socket_->Send(std::string("D,") + monitor)) {
        Fail();
        return false;
    }
    return true;
}
