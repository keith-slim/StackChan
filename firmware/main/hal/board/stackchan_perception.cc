#include "stackchan_perception.h"
#include <stackchan/port_stage1/sensor_monitor.h>
#include <stackchan/port_stage1/perception_test.h>
#include "perception_stream.h"
#include "wake_doa_job.h"
#include <stackchan/port_stage1/perception_mailbox.h>
#include <stackchan/port_stage1/conversation_perception_policy.h>
#include <stackchan/config/low_battery.h>
#include <stackchan/port_stage1/face_filter_guard.h>
#include <stackchan/port_stage1/tracking_evidence.h>

#include "sdkconfig.h"

#include "application.h"
#include "board.h"
#include "stackchan_camera.h"
#include "stackchan_display.h"
#include "system_info.h"
#include "stackchan/port_stage1/port_stage1.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <limits>
#include <string>
#include <utility>

#include <cJSON.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>

namespace {
constexpr char kTag[]                 = "Perception";
constexpr int kDoaTimeoutMs           = 1800;
constexpr size_t kDoaResponseLimit    = 8 * 1024;
constexpr int kTrackingIntervalMs     = PerceptionStream::IdlePollIntervalMs;
constexpr int kTrackingStartGraceMs   = 3000;
constexpr float kMinimumDoaConfidence = 0.04f;
using stackchan::perception::kMinimumFaceScore;

std::string Endpoint(const char* path)
{
    std::string endpoint = CONFIG_STACKCHAN_PERCEPTION_URL;
    while (!endpoint.empty() && endpoint.back() == '/') endpoint.pop_back();
    endpoint += path;
    return endpoint;
}

struct HttpTrace {
    const char* result = "not_started";
    int status = -1;
};

bool Post(const std::string& endpoint, const char* content_type, const void* body, size_t body_size, int timeout_ms,
          size_t response_limit, const std::initializer_list<std::pair<const char*, const char*>>& headers,
          std::string& response, HttpTrace* trace = nullptr, const char* method = "POST")
{
    const auto finish = [trace](const char* result, bool ok = false) {
        if (trace) trace->result = result;
        return ok;
    };
    response.clear();
    auto network = Board::GetInstance().GetNetwork();
    if (!network || (std::strcmp(method,"POST")==0 && (body == nullptr || body_size == 0))) return finish("network_body");
    auto http = network->CreateHttp(3);
    if (!http) return finish("http_alloc");

    http->SetTimeout(timeout_ms);
    if (content_type) http->SetHeader("Content-Type", content_type);
    for (const auto& header : headers) http->SetHeader(header.first, header.second);

    // HttpClient adds Content-Length for SetContent. The body and request
    // buffers exceed the allocator threshold and therefore live in PSRAM.
    if (body && body_size) http->SetContent(std::string(static_cast<const char*>(body), body_size));
    if (auto opened = http->Open(method, endpoint); !opened) {
        ESP_LOGW(kTag, "POST open failed: %s", endpoint.c_str());
        http->Close();
        return finish("http_open");
    }
    const auto status = http->GetStatusCode();
    if (trace) trace->status = status ? *status : -1;
    if (!status || *status != 200) {
        ESP_LOGW(kTag, "POST failed: endpoint=%s status=%d", endpoint.c_str(), status ? *status : -1);
        http->Close();
        return finish("http_status");
    }
    const size_t declared = http->GetBodyLength();
    if (declared > response_limit) {
        http->Close();
        return finish("http_size");
    }
    char chunk[1024];
    while (true) {
        // The bound also applies to bodies with no Content-Length header.
        const size_t room = response_limit - response.size();
        const size_t capacity = std::min(sizeof(chunk), room + 1);
        const auto read = http->Read(chunk, capacity);
        if (!read || *read < 0 || static_cast<size_t>(*read) > std::min(room, capacity)) {
            http->Close();
            response.clear();
            return finish("http_read");
        }
        if (*read == 0) break;
        response.append(chunk, static_cast<size_t>(*read));
    }
    http->Close();
    const bool complete = !response.empty() && (!declared || response.size() == declared);
    return finish(complete ? "ok" : "http_length", complete);
}

using stackchan::perception::JsonNumber;
bool PostWakeAudio(const int16_t* pcm, size_t frames, float& angle_deg, float& confidence)
{
    std::string response;
    if (!Post(Endpoint("/v1/audio/doa"), "application/octet-stream", pcm, frames * 2 * sizeof(int16_t), kDoaTimeoutMs, kDoaResponseLimit,
              {{"X-Sample-Rate", "16000"}, {"X-Channels", "2"}}, response))
        return false;
    cJSON* root   = cJSON_ParseWithLength(response.data(), response.size());
    // Preserve the server's configured sign/offset; the existing servo path clamps yaw.
    constexpr double max_float = std::numeric_limits<float>::max();
    const bool ok = cJSON_IsObject(root) &&
        JsonNumber(cJSON_GetObjectItemCaseSensitive(root, "angle_deg"), -max_float, max_float, angle_deg) &&
        JsonNumber(cJSON_GetObjectItemCaseSensitive(root, "confidence"), 0, 1, confidence);
    cJSON_Delete(root);
    return ok;
}

int AnalyzeWakeDirection(const int16_t* pcm, size_t frames)
{
    const auto started = esp_timer_get_time();
    float angle = 0.0f, confidence = 0.0f;
    const bool ok = PostWakeAudio(pcm, frames, angle, confidence);
    const bool usable = ok && confidence >= kMinimumDoaConfidence;
    if (ok)
        ESP_LOGI(kTag, "DOA angle=%.1f confidence=%.3f frames=%u", angle, confidence,
                 static_cast<unsigned>(frames));
    ESP_LOGI(kTag, "[TRACK_INIT] phase=doa result=%s elapsed_ms=%lu",
             usable ? "ok" : ok ? "low_confidence" : "failed",
             static_cast<unsigned long>((esp_timer_get_time() - started) / 1000));
    return usable ? static_cast<int>(std::clamp(angle, -70.0f, 70.0f) * 10.0f) : 0;
}

void YieldWakeDoa()
{
    vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(10)));
}

bool LaunchWakeDoa(stackchan::stage1::WakeDoaJob* job)
{
    const auto entry = [](void* context) {
        static_cast<stackchan::stage1::WakeDoaJob*>(context)->Run();
        vTaskDeleteWithCaps(nullptr);
    };
    TaskHandle_t task = nullptr;
    if (xTaskCreateWithCaps(entry, "wake_doa", 12288, job, 2, &task,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS)
        return true;
    ESP_LOGW(kTag, "[TRACK_INIT] phase=doa task=unavailable fallback=on_demand");
    return false;
}
}  // namespace

std::string StackChanPerception::MonitorUrl()
{
    return Endpoint("/monitor?device=") + SystemInfo::GetMacAddress();
}

bool StackChanPerception::NormalVisionConfig(const std::string& request, std::string& response)
{
    const bool write=!request.empty();
    // The same hardware identifier as the RTP metadata and monitor URL.
    // Never use an IP address, browser client ID, or session ID as a key.
    std::string device=SystemInfo::GetMacAddress();
    if(device.size()!=17) return false;
    for(size_t i=0;i<device.size();++i) {
        auto& ch=device[i];
        if(i%3==2) { if(ch!=':') return false; continue; }
        if(ch>='A' && ch<='F') ch=static_cast<char>(ch-'A'+'a');
        if(!((ch>='0' && ch<='9') || (ch>='a' && ch<='f'))) return false;
    }
    // A distinct path is deliberate: older servers ignored query strings
    // on /v1/config and would otherwise overwrite the shared configuration.
    if(!Post(Endpoint("/v1/config/device?device=")+device,write?"application/json":nullptr,
             write?request.data():nullptr,request.size(),1800,4096,{},response,nullptr,
             write?"POST":"GET")) return false;
    cJSON* root=cJSON_ParseWithLength(response.data(),response.size());
    const char* returned=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(root,"device"));
    const bool same=returned && device==returned;
    cJSON_Delete(root);
    if(!same) {
        response.clear();
        ESP_LOGW(kTag,"Device vision config identity mismatch");
    }
    return same;
}

StackChanPerception* StackChanPerception::instance_ = nullptr;

StackChanPerception::StackChanPerception(StackChanCamera* camera, StackChanAvatarDisplay* display)
    : camera_(camera), display_(display)
{
    instance_ = this;
    audio_ring_ =
        static_cast<int16_t*>(heap_caps_calloc(kRingFrames * 2, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!audio_ring_) ESP_LOGE(kTag, "Could not allocate dual-mic PSRAM ring");
}

StackChanPerception::~StackChanPerception()
{
    if (instance_ == this) instance_ = nullptr;
    heap_caps_free(audio_ring_);
}

void StackChanPerception::OnAudioInputFrame(const int16_t* samples, size_t frames, size_t channels,
                                            size_t microphone_channels)
{
    if (!audio_ring_ || !samples || channels < 2 || microphone_channels < 2) return;
    // This is side-channel DOA history. The audio task never waits for a copy.
    std::unique_lock<std::mutex> lock(audio_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return;
    const uint64_t begin = written_frames_.load(std::memory_order_relaxed);
    for (size_t frame = 0; frame < frames; ++frame) {
        const size_t destination     = static_cast<size_t>((begin + frame) % kRingFrames) * 2;
        const size_t source          = frame * channels;
        audio_ring_[destination]     = samples[source];
        audio_ring_[destination + 1] = samples[source + 1];
    }
    written_frames_.store(begin + frames, std::memory_order_release);
}

void StackChanPerception::OnWakeWordDetected()
{
    if (!audio_ring_ || !camera_ || stackchan::stage1::DetectionTestBusy()) return;
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_running_ && !stop_requested_.load(std::memory_order_acquire)) {
        ESP_LOGI(kTag, "Wake perception already running; keeping conversation path unblocked");
        return;
    }
    // Only an actual wake from idle can start a pre-conversation greeting.
    if (display_ && Application::GetInstance().GetDeviceState() == kDeviceStateIdle)
        display_->ArmWakeFaceSmile();
    snapshot_end_ = written_frames_.load(std::memory_order_acquire);
    if (worker_running_) {
        // 前のHTTP要求が戻り次第、新しいウェイクワードの追従を開始する。
        restart_requested_ = true;
        ESP_LOGI(kTag, "Queued new wake while previous tracking exits");
        return;
    }
    StartWorkerLocked(false);
}

bool StackChanPerception::StartWorkerLocked(bool test)
{
    stop_requested_.store(false, std::memory_order_release);
    worker_running_ = true;
    worker_test_ = test;
    TaskHandle_t task = nullptr;
    // Same worker/stack/priority for test and conversation.
    if (xTaskCreateWithCaps(WorkerEntry, "perception", 12288, this, 2, &task,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        worker_running_ = false;
        worker_test_ = false;
        ESP_LOGW(kTag, "Could not start PSRAM perception worker");
        return false;
    }
    return true;
}

bool StackChanPerception::StartTest()
{
    auto* self=instance_;
    if (!self || !self->camera_) return false;
    std::lock_guard<std::mutex> lock(self->worker_mutex_);
    if (self->worker_running_) return false;
    self->snapshot_end_=0;
    self->restart_requested_=false;
    return self->StartWorkerLocked(true);
}
void StackChanPerception::StopTest()
{
    auto* self=instance_;
    if (!self) return;
    std::lock_guard<std::mutex> lock(self->worker_mutex_);
    if (self->worker_test_) self->stop_requested_.store(true,std::memory_order_release);
}
bool StackChanPerception::WorkerRunning()
{
    auto* self=instance_;
    if (!self) return false;
    return self->worker_running_.load();
}
bool StackChanPerception::TestWorkerRunning()
{
    auto* self=instance_;
    if (!self) return false;
    return self->worker_running_.load() && self->worker_test_.load();
}

void StackChanPerception::OnConversationEnded()
{
    if (!stackchan::stage1::StopPerceptionOnConversationEnd(
            Application::GetInstance().IsWakeWordHandoffPending())) {
        ESP_LOGI(kTag, "Wake handoff pending; keeping face tracking worker");
        return;
    }
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_test_) return;
    stop_requested_.store(true, std::memory_order_release);
    restart_requested_ = false;
    stackchan::stage1::StopPersonSearch();
    ESP_LOGI(kTag, "Conversation ended; stopping face tracking");
}

void StackChanPerception::WorkerEntry(void* context)
{
    auto* self = static_cast<StackChanPerception*>(context);
    while (true) {
        uint64_t snapshot;
        bool test;
        {
            std::lock_guard<std::mutex> lock(self->worker_mutex_);
            if (self->restart_requested_) {
                self->restart_requested_ = false;
                self->stop_requested_.store(false, std::memory_order_release);
            }
            if (self->stop_requested_.load(std::memory_order_acquire)) {
                self->worker_running_ = false;
                self->worker_test_ = false;
                break;
            }
            snapshot = self->snapshot_end_;
            test = self->worker_test_;
        }
        self->RunWorker(snapshot,test);
        std::lock_guard<std::mutex> lock(self->worker_mutex_);
        if (!self->restart_requested_) {
            self->worker_running_ = false;
            self->worker_test_ = false;
            break;
        }
    }
    vTaskDeleteWithCaps(nullptr);
}

void StackChanPerception::RunWorker(uint64_t snapshot_end, bool test)
{
    const char* log_phase = "";
    const auto set_log_phase = [&](const char* phase) {
        if (std::strcmp(log_phase, phase) == 0) return;
        log_phase = phase;
        ESP_LOGI(kTag, "[TRACK_PHASE] phase=%s", phase);
    };
    set_log_phase("started");
    const size_t available = static_cast<size_t>(std::min<uint64_t>(snapshot_end, kSnapshotFrames));
    std::unique_ptr<int16_t[], decltype(&heap_caps_free)> snapshot(nullptr, heap_caps_free);
    const uint64_t first = snapshot_end - available;
    const auto fresh = [&] {
        return written_frames_.load(std::memory_order_acquire) - first <= kRingFrames;
    };
    if (available >= 256 && fresh()) {
        snapshot.reset(static_cast<int16_t*>(
            heap_caps_malloc(available * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
    }
    if (snapshot) {
        // The worker may have been delayed by task scheduling or allocation.
        // Recheck against the committed ring position while it cannot change.
        std::lock_guard<std::mutex> lock(audio_mutex_);
        if (!fresh()) {
            snapshot.reset();
        } else {
            const size_t offset = static_cast<size_t>(first % kRingFrames);
            const size_t before_wrap = std::min(available, kRingFrames - offset);
            constexpr size_t frame_bytes = 2 * sizeof(int16_t);
            std::memcpy(snapshot.get(), audio_ring_ + offset * 2, before_wrap * frame_bytes);
            std::memcpy(snapshot.get() + before_wrap * 2, audio_ring_, (available - before_wrap) * frame_bytes);
        }
    }

    stackchan::stage1::WakeDoaJob doa(std::move(snapshot), available, AnalyzeWakeDirection, YieldWakeDoa);
    bool initial_view_pending = !test;
    bool initial_valid_logged = false;

    const int64_t tracking_started_us = esp_timer_get_time();
    bool conversation_seen            = false;
    bool person_missing_logged        = false;
    bool face_filter_initialized      = false;
    bool wake_face_smile_shown         = false;
    bool face_center_locked           = false;
    stackchan::stage1::FacePitchHold face_pitch;
    stackchan::stage1::EvidenceWindow centered, face_missing, person_missing;
    bool person_acquired              = false;
    uint32_t last_test_revision = 0;
    int64_t last_result_us = tracking_started_us;
    bool result_hold_requested = false;
    using stackchan::stage1::SearchSide;
    SearchSide last_person_side = SearchSide::Unknown;
    bool face_sweep_attempted          = false;
    float filtered_center_x           = 0.5f;
    float filtered_center_y           = 0.5f;
    const std::string monitor_device  = SystemInfo::GetMacAddress();
    auto monitor_session              = static_cast<unsigned long>(esp_random());
    PerceptionStream stream;
    unsigned long frame_number = 0, monitor_frame = 0, reported_monitor_frame = 0;
    const char* monitor_phase = "search";
    float monitor_band = 0.0f;
    int monitor_yaw = 0, monitor_pitch = 0;
    using stackchan::stage1::ConversationPerceptionMode;
    const auto perception_mode = [test](DeviceState state) {
        if (test) return stackchan::stage1::DetectionTestActive() &&
            state==kDeviceStateIdle && !stackchan::low_battery::Active()
            ? ConversationPerceptionMode::Track : ConversationPerceptionMode::Blocked;
        return stackchan::stage1::ResolveConversationPerception(
            state, Application::GetInstance().IsStandaloneSpeechActive(),
            stackchan::low_battery::Active(), stackchan::stage1::IsSpeechTrackingPaused());
    };
    const auto reset_tracking_filter = [&] {
        face_filter_initialized = false;
        face_center_locked = false;
        face_pitch.Reset();
        centered.Reset();
        face_missing.Reset();
        person_missing.Reset();
        last_person_side = SearchSide::Unknown;
    };
    const char* wait_reason = "";
    const char* stop_reason = "conversation_end";
    const auto log_wait = [&](const char* reason, DeviceState state) {
        if (std::strcmp(wait_reason, reason) == 0) return;
        wait_reason = reason;
        ESP_LOGI(kTag, "[TRACK_WAIT] reason=%s state=%d", reason, static_cast<int>(state));
    };
    ESP_LOGI(kTag, "Realtime face tracking started");
    while (!stop_requested_.load(std::memory_order_acquire)) {
        int64_t frame_started_us = esp_timer_get_time();
        auto& app = Application::GetInstance();
        const bool wake_handoff = app.IsWakeWordHandoffPending();
        const auto loop_state = app.GetDeviceState();
        const bool conversation_active =
            stackchan::stage1::ConversationPerceptionAllowed(loop_state, app.IsStandaloneSpeechActive());
        conversation_seen = conversation_seen || conversation_active;
        const int64_t tracking_elapsed_ms = (frame_started_us - tracking_started_us) / 1000;
        if (test && perception_mode(loop_state)==ConversationPerceptionMode::Blocked) {
            stop_reason="test_end";
            break;
        }
        if (!test && !wake_handoff && ((conversation_seen && loop_state == kDeviceStateIdle) ||
            (!conversation_seen && tracking_elapsed_ms >= kTrackingStartGraceMs))) {
            stop_reason = conversation_seen ? "idle" : "start_timeout";
            break;
        }

        // 独り言から会話へつなぐ際の一時的な待機で追従を終了させない。
        if (!test && wake_handoff && loop_state == kDeviceStateIdle) {
            last_person_side = SearchSide::Unknown;
            stream.Close();
            log_wait("wake_handoff", loop_state);
            vTaskDelay(pdMS_TO_TICKS(kTrackingIntervalMs));
            continue;
        }

        // Only a non-conversation state or power protection blocks vision.
        // A speech gesture reserves the neck, never the camera or monitor.
        const auto loop_mode = perception_mode(loop_state);
        if (loop_mode == ConversationPerceptionMode::Blocked) {
            last_result_us=frame_started_us;
            stream.Close();
            log_wait(stackchan::low_battery::Active() ? "low_battery" :
                     app.IsStandaloneSpeechActive() ? "standalone" : "state", loop_state);
            set_log_phase("paused");
            reset_tracking_filter();
            vTaskDelay(pdMS_TO_TICKS(kTrackingIntervalMs));
            continue;
        }

        if (loop_mode == ConversationPerceptionMode::Track && !result_hold_requested &&
            frame_started_us-last_result_us>=1000000) {
            // Stop only perception-owned motion, including an ongoing sweep.
            if (test) {
                result_hold_requested=stackchan::stage1::RequestPerceptionLook(0,0,false);
            } else {
                stackchan::stage1::StopPersonSearch();
                result_hold_requested=true;
            }
            if (result_hold_requested) {
                const auto saved_side=last_person_side;
                reset_tracking_filter();
                last_person_side=saved_side;
                ESP_LOGW(kTag,"[TRACK_WAIT] reason=result_timeout");
            }
        }
        if (*wait_reason) log_wait("resumed", loop_state);
        wait_reason = "";
        // Start the one-shot DOA request before the first vision request.
        // The existing worker owns image decisions and all servo requests.
        if (initial_view_pending) doa.Start(LaunchWakeDoa);

        if (!stream.Connected()) {
            if (!stream.Connect(Endpoint(""))) {
                person_missing.Reset();
                face_missing.Reset();
                centered.Reset();
                face_pitch.ResetMotion();
                vTaskDelay(pdMS_TO_TICKS(kTrackingIntervalMs));
                continue;
            }
            monitor_session = static_cast<unsigned long>(stream.Session());
            monitor_frame = reported_monitor_frame = 0;
            monitor_phase = "search";
            monitor_band = 0.0f;
            monitor_yaw = monitor_pitch = 0;
            // Recheck conversation state after socket setup / DNS.
            continue;
        }

        // Publish the correction for the exact received frame without waiting
        // for another camera capture. Old correction data is never attached to
        // a different frame.
        if (monitor_frame && monitor_frame != reported_monitor_frame) {
            char decision[112];
            std::snprintf(decision, sizeof(decision), "%s,%lu,%lu,%lu,%s,%.4f,%d,%d",
                          monitor_device.c_str(), monitor_session, frame_number + 1, monitor_frame,
                          monitor_phase, monitor_band, monitor_yaw, monitor_pitch);
            if (!stream.ReportDecision(decision)) {
                stream.WaitForWork();
                continue;
            }
            reported_monitor_frame = monitor_frame;
        }

        PerceptionStream::Result result;
        if (!stream.Take(result)) {
            if (stream.Due(esp_timer_get_time())) {
                PerceptionStream::Context context;
                context.frame = stream.Pending() ? frame_number : ++frame_number;
                context.state = loop_state;
                context.generation = stackchan::stage1::PerceptionGeneration();
                context.observe_only = loop_mode == ConversationPerceptionMode::ObserveOnly;
                context.was_searching = !test && stackchan::stage1::IsPersonSearchActive();
                if (test) context.test=stackchan::stage1::GetDetectionTestConfig();
                context.request_gaze = test ? context.test.Gaze() :
                    loop_mode == ConversationPerceptionMode::Track &&
                    loop_state == kDeviceStateListening && !context.was_searching &&
                    !stackchan::stage1::IsPersonSearchStopping();
                char monitor_header[112];
                std::snprintf(monitor_header, sizeof(monitor_header), "%s,%lu,%lu,%lu,%s,%.4f,%d,%d",
                              monitor_device.c_str(), monitor_session, context.frame, monitor_frame,
                              monitor_phase, monitor_band, monitor_yaw, monitor_pitch);
                const char* send_stop="none";
                const auto sent = stream.Advance(*camera_, context, monitor_header, send_stop, stop_requested_);
                // Drain received results between stages before starting more
                // expensive work. A pending image never grows into a queue.
                if (sent == PerceptionStream::SendResult::Prepared) continue;
                if (sent == PerceptionStream::SendResult::Waiting) {
                    stream.WaitForWork();
                    continue;
                }
                stream.RecordSend(context,sent,send_stop);
                if (sent == PerceptionStream::SendResult::CaptureFailed || sent == PerceptionStream::SendResult::Disconnected) {
                    person_missing.Reset();
                    face_missing.Reset();
                    centered.Reset();
                    face_pitch.ResetMotion();
                }
            }
            // No result yet is not "no person".
            stream.WaitForWork();
            continue;
        }

        const auto& context = result.context;
        const float minimum_face = context.test.face_follow/100.0f;
        const float minimum_body = context.test.body_follow/100.0f;
        frame_started_us = context.started_us;
        const auto mode_at_capture = context.observe_only ? ConversationPerceptionMode::ObserveOnly : ConversationPerceptionMode::Track;
        const bool was_searching = context.was_searching;
        const uint32_t generation = context.generation;
        const uint32_t captured = static_cast<uint32_t>(frame_started_us / 1000);
        const uint32_t max_age_ms = stackchan::perception_transport::AgeMs(context.width,context.height);
        const auto& [center_x, center_y, score, face_height, body_target_x, body_target_y,
                     body_score, valid_frame, face_detected, gaze] = result.vision;
        const bool current_frame = generation == stackchan::stage1::PerceptionGeneration() &&
            stackchan::stage1::IsPerceptionFresh(static_cast<uint32_t>(esp_timer_get_time() / 1000), captured, max_age_ms);
        stackchan::stage1::sensors::NoteVision(context.frame, frame_started_us / 1000,
            valid_frame && current_frame, valid_frame && current_frame && face_detected && score >= minimum_face,
            valid_frame && current_frame && body_score >= minimum_body);
        const auto age_ms = static_cast<unsigned long>((esp_timer_get_time() - frame_started_us) / 1000);
        if (initial_view_pending && !initial_valid_logged) {
            initial_valid_logged = valid_frame && current_frame;
            ESP_LOGI(kTag, "[TRACK_INIT] phase=vision elapsed_ms=%lu valid=%d fresh=%d doa_ready=%d",
                     age_ms, valid_frame, current_frame, doa.Ready());
        }
        const auto state_after = app.GetDeviceState();
        const auto log_frame = [&](const char* decision) {
            if(!valid_frame) ESP_LOGW(kTag,"[TRACK_FRAME] n=%lu result=%s io=invalid_json",context.frame,decision);
        };
        if (stop_requested_.load(std::memory_order_acquire)) {
            log_frame("stop");
            break;
        }
        const auto mode_after_capture = perception_mode(state_after);
        if (mode_after_capture == ConversationPerceptionMode::Blocked) {
            log_frame(stackchan::low_battery::Active() ? "low_battery" :
                      app.IsStandaloneSpeechActive() ? "standalone" : "state");
            reset_tracking_filter();
            continue;
        }
        // Even if the neck lease ended during HTTP, do not issue corrections
        // from a frame captured while a gesture owned the servos.
        if (mode_at_capture == ConversationPerceptionMode::ObserveOnly ||
            mode_after_capture == ConversationPerceptionMode::ObserveOnly) {
            last_result_us=esp_timer_get_time();
            log_frame("neck_busy");
            set_log_phase("paused");
            reset_tracking_filter();
            if (valid_frame && current_frame) {
                const bool face = face_detected && score >= minimum_face;
                const bool body = body_score >= minimum_body;
                monitor_frame = context.frame;
                monitor_phase = face ? "face" : body ? "body" : "search";
                monitor_band = 0.0f;
                monitor_yaw = monitor_pitch = 0;
                if (!test && face && !wake_face_smile_shown && display_ &&
                    !stop_requested_.load(std::memory_order_acquire))
                    wake_face_smile_shown = display_->ShowWakeFaceSmile();
            }
            stream.WaitForWork();
            continue;
        }
        const bool generation_matches = generation == stackchan::stage1::PerceptionGeneration();
        const bool age_valid = stackchan::stage1::IsPerceptionFresh(static_cast<uint32_t>(esp_timer_get_time() / 1000), captured, max_age_ms);
        if (!generation_matches || !age_valid || !valid_frame) {
            log_frame(!valid_frame ? "invalid" : !generation_matches ? "generation" : "stale");
            person_missing.Reset();
            face_missing.Reset();
            centered.Reset();
            face_pitch.ResetMotion();
            stream.WaitForWork();
            continue;
        }
        last_result_us=esp_timer_get_time();
        if (result_hold_requested) {
            result_hold_requested=false;
            ESP_LOGI(kTag,"[TRACK_WAIT] reason=result_resumed");
        }
        monitor_frame = context.frame;
        monitor_phase = "search";
        monitor_band = 0.0f;
        monitor_yaw = monitor_pitch = 0;
        // A changed setting invalidates the previous filter and motion target.
        if (test && context.test.revision!=last_test_revision) {
            reset_tracking_filter();
            person_acquired=false;
            last_test_revision=context.test.revision;
        }
        const bool tracking_face = face_detected && score >= minimum_face;
        const bool tracking_body = body_score >= minimum_body;
        const bool searching = !test && stackchan::stage1::IsPersonSearchActive();
        const bool settling = !test && (was_searching || stackchan::stage1::IsPersonSearchStopping());
        // Keep the actual image observation, including a detection that
        // stops a sweep, before filtering or servo requests.
        if ((searching || !settling) && (tracking_face || tracking_body)) {
            last_person_side = stackchan::stage1::ObservedPersonSide(
                tracking_face ? center_x : body_target_x, tracking_face);
        }
        if (searching) {
            set_log_phase("search");
            face_pitch.Reset();
            if (tracking_face || tracking_body) {
                const bool found_face = tracking_face;
                stackchan::stage1::StopPersonSearch();
                person_acquired = true;
                person_missing.Reset();
                if (!found_face && !face_sweep_attempted) {
                    stackchan::stage1::StartFacePitchSearch();
                    face_sweep_attempted = true;
                }
                ESP_LOGI(kTag, "[PERSON_SEARCH] found %s", found_face ? "face" : "body");
                if (!test && found_face && !wake_face_smile_shown && display_ &&
                    !stop_requested_.load(std::memory_order_acquire))
                    wake_face_smile_shown = display_->ShowWakeFaceSmile();
                face_filter_initialized = false;
                face_center_locked = false;
                centered.Reset();
                face_missing.Reset();
            }
            // No tracking corrections from a frame captured during a sweep.
            // Use a fresh image after the stop is applied by Stage1.
            stream.WaitForWork();
            continue;
        }
        if (settling) {
            set_log_phase("search");
            face_pitch.Reset();
            stream.WaitForWork();
            continue;
        }
        if (initial_view_pending) {
            // 最初に有効な画像を得るまで首の探索を始めない。すでに見えている
            // 人物には、通常の顔・身体追従をそのまま適用する。
            if (tracking_face || tracking_body) {
                initial_view_pending = false;
                doa.DiscardUnstarted();
                ESP_LOGI(kTag, "[PERSON_SEARCH] initial view found %s", tracking_face ? "face" : "body");
            } else {
                // Wait only while this empty view is still fresh. If DOA
                // takes longer, acquire another image instead of sweeping
                // on stale evidence. No lock is held during either request.
                const auto eligible = [&] {
                    return perception_mode(app.GetDeviceState()) == ConversationPerceptionMode::Track &&
                        generation == stackchan::stage1::PerceptionGeneration() &&
                        stackchan::stage1::IsPerceptionFresh(static_cast<uint32_t>(esp_timer_get_time() / 1000), captured, max_age_ms);
                };
                doa.ResolveFallback();
                while (!doa.Ready() && !stop_requested_.load(std::memory_order_acquire) && eligible())
                    YieldWakeDoa();

                std::lock_guard<std::mutex> lock(worker_mutex_);
                if (stop_requested_.load(std::memory_order_acquire)) break;
                if (!doa.Ready() || !eligible()) continue;
                const int wake_yaw_delta = doa.YawDelta();
                initial_view_pending = false;
                ESP_LOGI(kTag, "[PERSON_SEARCH] initial view empty; starting sweep yaw=%d", wake_yaw_delta);
                stackchan::stage1::RequestWakeSearchPitch();
                stackchan::stage1::StartPersonSearch(wake_yaw_delta);
                continue;
            }
        }

        if (!tracking_face) {
            face_pitch.ResetMotion();
        }
        if (tracking_face) {
            set_log_phase("face");
            if (stackchan::stage1::IsFacePitchSearchRequested()) {
                stackchan::stage1::StopFacePitchSearch();
                ESP_LOGI(kTag, "[FACE_PITCH_SEARCH] face found score=%.3f", score);
            }
            person_missing_logged = false;
            person_acquired = true;
            person_missing.Reset();
            face_missing.Reset();
            if (!test && !wake_face_smile_shown && display_ && !stop_requested_.load(std::memory_order_acquire))
                wake_face_smile_shown = display_->ShowWakeFaceSmile();
            // 距離や検出枠の揺れをそのままサーボへ渡さず、中心座標を平滑化する。
            constexpr float kFilterAlpha = 0.35f;
            if (!face_filter_initialized) {
                filtered_center_x      = center_x;
                filtered_center_y      = center_y;
                face_filter_initialized = true;
            } else {
                filtered_center_x += (center_x - filtered_center_x) * kFilterAlpha;
                filtered_center_y += (center_y - filtered_center_y) * kFilterAlpha;
            }
            const float filtered_x = filtered_center_x - 0.5f;
            const float filtered_y = 0.5f - filtered_center_y;
            const float raw_x = center_x - 0.5f;
            const float raw_y = 0.5f - center_y;
            const bool face_centered = stackchan::stage1::FaceCenterEligible(raw_x, raw_y, filtered_x, filtered_y);
            const float error_x = stackchan::stage1::GuardedFaceError(raw_x, filtered_x, 0.025f);
            const int pitch_delta = face_pitch.UpdateDelta(raw_y, filtered_y, face_height);
            // 左右は中央での有効観測が500ms継続すれば固定する。上下は独立した保持条件。
            if (face_center_locked) {
                if (stackchan::stage1::FaceCenterLost(raw_x, raw_y, filtered_x, filtered_y)) {
                    face_center_locked = false;
                    centered.Reset();
                }
            } else if (face_centered) {
                centered.Observe(captured, max_age_ms);
                if (centered.Reached(stackchan::stage1::kFaceCenterHoldMs)) face_center_locked = true;
            } else {
                centered.Reset();
            }
            // CoreS3実機のyaw負方向が画像の左、pitch正方向が画像の上を向く。
            const int yaw_delta = face_center_locked || std::abs(error_x) < 0.025f
                                      ? 0
                                      : static_cast<int>(std::clamp(error_x * 500.0f, -160.0f, 160.0f));
            monitor_phase = "face";
            monitor_band = face_pitch.ResumeBand();
            if (stackchan::stage1::RequestPerceptionLook(yaw_delta, pitch_delta, true, captured, generation, max_age_ms, context.pose_us)) {
                monitor_yaw = yaw_delta;
                monitor_pitch = pitch_delta;
            }
        } else if (stackchan::stage1::IsFacePitchSearchRequested()) {
            set_log_phase("search");
            // Keep acquiring faces while pitch sweeps; don't replace the sweep
            // with a zero/deadband body correction or a transient missing frame.
        } else if (tracking_body) {
            person_missing_logged = false;
            person_acquired = true;
            person_missing.Reset();
            face_missing.Observe(captured, max_age_ms);
            centered.Reset();
            // 一瞬の顔検出抜けでは切り替えない。FPSに依存しない観測時間を使う。
            if (face_missing.Reached(stackchan::stage1::kFaceResetMs)) {
                face_filter_initialized = false;
                face_pitch.Reset();
                face_center_locked      = false;
                centered.Reset();
            }
            if ((test && !context.test.Face()) || face_missing.Reached(stackchan::stage1::kFaceFallbackMs)) {
                set_log_phase("body");
                const float error_x = body_target_x - 0.5f;
                const float error_y = 0.5f - body_target_y;
                const int yaw_delta = std::abs(error_x) < 0.05f ? 0
                    : static_cast<int>(std::clamp(error_x * 500.0f, -160.0f, 160.0f));
                const int pitch_delta = std::abs(error_y) < 0.08f
                                            ? 0
                                            : static_cast<int>(std::clamp(error_y * 300.0f, -100.0f, 100.0f));
                monitor_phase = "body";
                if (stackchan::stage1::RequestPerceptionLook(yaw_delta, pitch_delta, false, captured, generation, max_age_ms, context.pose_us)) {
                    monitor_yaw = yaw_delta;
                    monitor_pitch = pitch_delta;
                }
            }
        } else {
            face_missing.Observe(captured, max_age_ms);
            centered.Reset();
            if (face_missing.Reached(stackchan::stage1::kFaceResetMs)) {
                face_filter_initialized = false;
                face_pitch.Reset();
                face_center_locked      = false;
                centered.Reset();
            }
            if (!person_missing_logged) {
                ESP_LOGI(kTag, "No face or body in view; keeping audio direction and tracking");
                person_missing_logged = true;
            }
            if (valid_frame && person_acquired) {
                stackchan::stage1::RequestPerceptionLook(0, 0, false, captured, generation, max_age_ms);
                person_missing.Observe(captured, max_age_ms);
                if (!test && person_missing.Reached(stackchan::stage1::kPersonLossMs) && !stop_requested_.load(std::memory_order_acquire) &&
                    stackchan::stage1::ConversationPerceptionAllowed(app.GetDeviceState(), app.IsStandaloneSpeechActive())) {
                    person_acquired = false; // one bounded sweep per loss, not endless retries
                    person_missing.Reset();
                    set_log_phase("search");
                    ESP_LOGI(kTag, "[PERSON_SEARCH] restart: person lost side=%d", static_cast<int>(last_person_side));
                    stackchan::stage1::ResumePersonSearch(last_person_side);
                    last_person_side = SearchSide::Unknown;
                }
            } else if (!valid_frame) {
                person_missing.Reset();
            }
        }

        stream.WaitForWork();
    }
    stream.Close();
    if (!test) stackchan::stage1::StopPersonSearch();
    ESP_LOGI(kTag, "[TRACK_STOP] reason=%s frames=%lu", stop_reason, frame_number);
    set_log_phase("stopped");
    ESP_LOGI(kTag, "Realtime face tracking stopped");
}

