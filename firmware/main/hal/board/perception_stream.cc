#include "perception_stream.h"
#include "perception_capture_policy.h"
#include "rtp_header.h"
#include <cJSON.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stackchan/port_stage1/perception_mailbox.h>
#include <stackchan/port_stage1/port_stage1.h>
#include <stackchan/services/settings/settings_manager.h>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <unistd.h>
#include <utility>

namespace {
constexpr char kTag[] = "PerceptionStream";
constexpr int64_t kReconnectUs = 1000000;
constexpr size_t kResponseLimit = stackchan::rtp::kMaxPacket;
namespace transport = stackchan::perception_transport;
bool LocalPressure(int error) {
    return error == EAGAIN || error == EWOULDBLOCK || error == ENOMEM || error == ENOBUFS || error == EINTR;
}
}

PerceptionStream::~PerceptionStream() { Close(); }
bool PerceptionStream::Connected() const { return fd_ >= 0; }

void PerceptionStream::Close()
{
    if (fd_ >= 0) {
        if (!last_monitor_.empty()) SendControl("C,", last_monitor_.c_str());
        close(fd_);
        fd_ = -1;
    }
    prefetch_.Close();
    prefetch_policy_={};
    pacer_.Reset();
    ClearPrepared();
    mjpeg_encoder_.Reset();
    mjpeg_raw_ = {};
    loan_retry_ = {};
    contexts_ = {};
    last_monitor_.clear();
    last_capture_us_ = -1;
    tx_resume_us_ = 0;
    immediate_turns_ = 0;
    previous_capture_ = {};
    large_gate_ = {};
}

bool PerceptionStream::ReleaseLoan()
{
    const bool borrowed=mjpeg_raw_.HasBorrowed();
    const bool returned=mjpeg_raw_.ReleaseBorrowed();
    if(!returned) {
        loan_retry_.Block();
        ESP_LOGW(kTag,"[TRACK_DVP_LOAN] blocked=qbuf");
    } else if(borrowed && loan_retry_.Returned()) {
        ESP_LOGI(kTag,"[TRACK_DVP_LOAN] recovered=1");
    }
    return returned;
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
    // UDP is explicitly local/LAN; do not silently downgrade HTTPS.
    if (endpoint.compare(0, 7, "http://") != 0) { Fail(); return false; }
    const auto end = endpoint.find('/',7);
    const auto authority = endpoint.substr(7,end==std::string::npos?end:end-7);
    const auto colon = authority.rfind(':');
    const auto host = authority.substr(0,colon);
    const auto port = colon==std::string::npos?std::string("80"):authority.substr(colon+1);
    if (host.empty() || port.empty() || host.find('@')!=std::string::npos) { Fail(); return false; }
    addrinfo hints{};
    hints.ai_family=AF_INET; hints.ai_socktype=SOCK_DGRAM;
    addrinfo* address=nullptr;
    if (getaddrinfo(host.c_str(),port.c_str(),&hints,&address)!=0 || !address) { Fail(); return false; }
    fd_=socket(AF_INET,SOCK_DGRAM,0);
    bool ok=false;
    if(fd_>=0) {
        const int flags=fcntl(fd_,F_GETFL,0);
        ok=flags>=0 && fcntl(fd_,F_SETFL,flags|O_NONBLOCK)>=0 &&
           connect(fd_,address->ai_addr,address->ai_addrlen)==0;
    }
    freeaddrinfo(address);
    if(!ok) { Fail(); return false; }
    session_=esp_random();
    if (!session_) session_=1;
    sequence_=esp_random(); timestamp_offset_=esp_random();
    ESP_LOGI(kTag,"[TRACK_STREAM] RTP/UDP ready sid=%lu (no handshake)",static_cast<unsigned long>(session_));
    return true;
}

void PerceptionStream::RecordSend(const Context& context, SendResult result, const char* stop) {
    const bool policy = std::strcmp(stop,"policy_change")==0 ||
        (result==SendResult::CaptureFailed &&
         (std::strcmp(context.camera.result,"stale_prepared")==0 ||
          std::strcmp(context.camera.result,"stale_capture")==0 ||
          std::strcmp(context.camera.result,"stale_jpeg")==0));
    if(!policy && result==SendResult::CaptureFailed)
        ESP_LOGW(kTag,"[TRACK_SEND] n=%lu result=%s",context.frame,context.camera.result);
}

bool PerceptionStream::Due(int64_t now) const {
    if (Pending()) return true;
    if (now<tx_resume_us_) return false;
    if (prefetch_.Busy()) return prefetch_.Ready();
    const bool blocked = large_gate_.Blocks(now, stackchan::stage1::PerceptionGeneration());
    if (!transport::CaptureAllowed(blocked, large_gate_.frame != 0)) return false;
    return stackchan::perception_rate::Due(now, last_capture_us_,
        stackchan::stage1::SettingsManager::PerceptionFps());
}

void PerceptionStream::WaitForWork()
{
    const int64_t now = esp_timer_get_time();
    const auto generation = stackchan::stage1::PerceptionGeneration();
    const bool blocked = large_gate_.Blocks(now,generation);
    const bool waiting = blocked && (Pending()
        ? transport::Large(prepared_.width,prepared_.height) && prepared_.generation==generation
        : !transport::CaptureAllowed(blocked,large_gate_.frame!=0));
    const int64_t next_capture = std::max(tx_resume_us_,last_capture_us_ < 0 ? now :
        last_capture_us_ + stackchan::perception_rate::IntervalUs(
            stackchan::stage1::SettingsManager::PerceptionFps()));
    const auto wait_us = !Pending() && prefetch_.Busy() && !prefetch_.Ready()
        ? transport::kMaxActiveWaitUs
        : transport::WaitUs(now,next_capture,Pending(),waiting,large_gate_.until_us);
    // Bound consecutive immediate returns, including a continuously readable
    // socket, to leave time for lower-priority tasks.
    const auto idle_tick = [&] {
        immediate_turns_ = 0;
        vTaskDelay(1);
    };
    if (++immediate_turns_ >= 8) { idle_tick(); return; }
    if (!Connected() || fd_ >= FD_SETSIZE) { idle_tick(); return; }
    if (!wait_us) return;
    fd_set ready;
    FD_ZERO(&ready);
    FD_SET(fd_,&ready);
    timeval timeout{};
    timeout.tv_usec = static_cast<decltype(timeout.tv_usec)>(wait_us);
    const int rc = select(fd_+1,&ready,nullptr,nullptr,&timeout);
    if (rc < 0) { idle_tick(); return; }
    if (esp_timer_get_time()-now >= 1000) immediate_turns_=0;
}

PerceptionStream::SendResult PerceptionStream::Advance(StackChanCamera& camera, Context& context, const char* monitor, const char*& stop, const std::atomic<bool>& stop_requested)
{
    using Stage = transport::Stage;
    using Action = transport::Action;
    context.quality = stackchan::stage1::SettingsManager::PerceptionJpegQuality();
    auto& raw = mjpeg_raw_;
    // Any early exit other than a staged raw capture returns the DMA loan.
    // Copied fallback buffers are retained for reuse.
    struct ReleaseUnstaged {
        PerceptionStream& owner;
        const Stage& stage;
        ~ReleaseUnstaged() { if (stage != Stage::Captured) owner.ReleaseLoan(); }
    } release_unstaged{*this, stage_};
    stackchan::rtp_jpeg::Frame compressed;
    const auto eligible = [&](const Context& frame) {
        return !stop_requested.load(std::memory_order_acquire) &&
            frame.generation == stackchan::stage1::PerceptionGeneration();
    };
    const auto fresh = [](const Context& frame) {
        return stackchan::stage1::IsPerceptionFresh(
            static_cast<uint32_t>(esp_timer_get_time()/1000),
            static_cast<uint32_t>(frame.started_us/1000),
            transport::AgeMs(frame.width,frame.height));
    };
    if (Pending()) {
        const bool compatible = prepared_.SamePolicy(context) && eligible(prepared_);
        context = prepared_;
        const bool age_ok = fresh(context);
        const bool waiting = transport::Large(context.width,context.height) &&
            large_gate_.Blocks(esp_timer_get_time(),context.generation);
        const auto action = transport::Next(stage_,compatible,age_ok,waiting);
        if (action == Action::Discard) {
            ClearPrepared();
            context.camera.result = stop = compatible ? "stale_prepared" : "policy_change";
            return SendResult::CaptureFailed;
        }
        if (action == Action::Wait) return SendResult::Waiting;
        if (action == Action::Encode) {
            const auto* failure = mjpeg_encoder_.Encode(raw.Pixels(),raw.size,raw.width,raw.height,
                raw.format,context.quality,compressed);
            if(failure) ESP_LOGW(kTag,"[TRACK_JPEG] n=%lu q=%d result=%s",
                context.frame,context.quality,failure);
            const bool returned = ReleaseLoan();
            if (failure || !returned || !eligible(context) || !fresh(context)) {
                ClearPrepared();
                context.camera.result = stop = failure ? failure :
                    (!returned ? "camera_qbuf" : (!eligible(context) ? "policy_change" : "stale_jpeg"));
                return SendResult::CaptureFailed;
            }
            context.format = stackchan::rtp_jpeg::kFourcc;
            prepared_ = context;
            prepared_jpeg_ = compressed;
            stage_ = Stage::Encoded;
            return SendResult::Prepared;
        }
        // The encoder output remains owned by this stream until the next
        // encode. Clear only the staged descriptor, not its storage.
        compressed = prepared_jpeg_;
        ClearPrepared();
    } else {
        auto previous = previous_capture_;
        const bool probe=loan_retry_.ProbeDue(esp_timer_get_time()) && !camera.RecoveryPending();
        if(probe && prefetch_.Active()) {
            // Never interrupt an in-flight capture. Join the copied producer
            // at a frame boundary and discard its completed slot before a loan.
            if(prefetch_.Busy() && !prefetch_.Ready()) return SendResult::Waiting;
            prefetch_.Close();
            prefetch_policy_={};
            previous={}; previous_capture_={};
        }
        bool captured=false;
        if(prefetch_.Ready()) {
            const bool compatible=prefetch_policy_.SamePolicy(context) && eligible(context);
            int64_t started=-1;
            captured=prefetch_.Take(raw,context.camera,started,compatible);
            prefetch_policy_={};
            if(compatible) {
                context.started_us=last_capture_us_=started;
                if(!captured && std::strcmp(context.camera.result,"prefetch_busy")!=0) {
                    previous_capture_={};
                    stop=context.camera.result;
                    return SendResult::CaptureFailed;
                }
            } else {
                // The producer may have advanced the DVP queue; its old
                // policy cannot authorize reuse for a different generation.
                previous={};
            }
        }
        const bool same_policy = previous.frame && previous.SamePolicy(context);
        previous_capture_ = {};
        if(!captured) {
            context.started_us = esp_timer_get_time();
            last_capture_us_ = context.started_us;
            const bool recent_queue =
                stackchan::perception_capture::RecentQueue(context.started_us,previous.camera.requeued_us);
            const auto previous_us = same_policy && recent_queue
                ? previous.camera.capture_started_us : -1;
            const bool allow_loan=loan_retry_.Allow(context.started_us) &&
                !prefetch_.Active() && !camera.RecoveryPending();
            if (!camera.CaptureRaw(raw,&context.camera,previous_us,false,allow_loan)) {
                if (camera.RecoveryPending() || std::strcmp(context.camera.result,"camera_qbuf")==0) {
                    loan_retry_.Block();
                } else if(context.camera.zero_copy || probe) {
                    const auto retry=loan_retry_.Failed(esp_timer_get_time());
                    if(context.camera.zero_copy)
                        ESP_LOGW(kTag,"[TRACK_DVP_LOAN] fallback=copy result=%s retry_ms=%lu",
                            context.camera.result,static_cast<unsigned long>(retry/1000));
                }
                stop = context.camera.result; return SendResult::CaptureFailed;
            }
            // The driver may decline a loan (e.g. changed format or recovery
            // guard). Keep copy fallback and back off without restarting it
            // on every frame. A real loan is confirmed at QBUF, not DQBUF.
            if(probe && !raw.HasBorrowed()) loan_retry_.Failed(esp_timer_get_time());
        }
        if (context.camera.image_started_us >= 0 &&
            context.camera.image_started_us < context.started_us)
            context.started_us = context.camera.image_started_us;
        context.width=raw.width; context.height=raw.height; context.format=raw.format;
        const auto queued = context.camera.queued_us >= 0 ? context.camera.queued_us :
            (same_policy && context.camera.discarded_frames == 0 ? previous.camera.requeued_us : -1);
        context.pose_us = stackchan::perception_capture::PoseTime(queued,context.camera.dequeued_us);
        previous_capture_ = context;
        if (!Connected()) return SendResult::Disconnected;
        if (!fresh(context)) {
            context.camera.result=stop="stale_capture"; return SendResult::CaptureFailed;
        }
        if (!stackchan::rtp::Supported(raw.width,raw.height,raw.format,raw.size)) {
            context.camera.result="unsupported_rtp_format"; return SendResult::CaptureFailed;
        }
        if (!eligible(context)) {
            context.camera.result=stop="policy_change"; return SendResult::CaptureFailed;
        }
        // With a loan the second DVP buffer captures concurrently in hardware.
        // Only the copied fallback needs the existing software producer.
        // VGA retains its reply gate and original serial capture path.
        if(!raw.HasBorrowed() && raw.width==320 && raw.height==240 && mjpeg_encoder_.Ready() &&
            prefetch_.Schedule(camera,raw,context.generation,context.camera.requeued_us,
                context.camera.capture_started_us,last_capture_us_+stackchan::perception_rate::IntervalUs(
                    stackchan::stage1::SettingsManager::PerceptionFps()),stop_requested))
            prefetch_policy_=context;
        prepared_ = context;
        stage_ = Stage::Captured;
        return SendResult::Prepared;
    }
    const bool large = transport::Large(raw.width,raw.height);
    const uint32_t max_age_ms = transport::AgeMs(raw.width,raw.height);
    char metadata[192];
    const auto& t=context.test;
    const int length=t.revision ? std::snprintf(metadata,sizeof(metadata),
        "%s,%d,%d,%lu,T;%d;%d;%d;%d;%d;%d;%d;%d;%d;%lu",monitor,
        raw.width,raw.height,static_cast<unsigned long>(stackchan::rtp_jpeg::kFourcc),
        t.mask,t.body_threshold,t.body_follow,t.face_threshold,t.face_follow,
        t.nms,t.min_face,t.contact,t.away,static_cast<unsigned long>(t.revision)) :
        std::snprintf(metadata,sizeof(metadata),"%s,%d,%d,%lu,%d",monitor,
        raw.width,raw.height,static_cast<unsigned long>(stackchan::rtp_jpeg::kFourcc),context.request_gaze?1:0);
    if(length<=0 || static_cast<size_t>(length)>=sizeof(metadata)) {
        context.camera.result="metadata"; return SendResult::CaptureFailed;
    }
    last_monitor_=monitor;
    const auto started=esp_timer_get_time();
    // Match IsPerceptionFresh's inclusive millisecond age limit exactly.
    const int64_t image_deadline_us=(context.started_us/1000+
        max_age_ms+1)*1000;
    const int64_t send_budget_us=transport::BudgetUs(raw.width,raw.height);
    const int64_t retry_deadline_us=transport::SendDeadline(started,image_deadline_us,raw.width,raw.height);
    const uint32_t stamp=timestamp_offset_+static_cast<uint32_t>(last_capture_us_*9/100);
    unsigned packets=0, pressure=0;
    int error=0;
    transport::LocalBackoff backoff;
    pacer_.BeginFrame();
    retry_wait_.BeginFrame();
    const auto send_packet=[&](const uint8_t* packet,size_t size) {
            // Pace only between bursts, never after the final datagram.
            const auto gap=pacer_.BeforePacket();
            if(gap>0 && esp_timer_get_time()<retry_deadline_us)
                retry_wait_.PaceUntil(retry_deadline_us,gap);
            // Only retry a local enqueue failure: a successfully enqueued
            // datagram is never retransmitted. Abandon this frame on overload.
            while(true) {
                const auto before=esp_timer_get_time();
                if(before-started>=send_budget_us) { stop="send_budget"; break; }
                if(!large && backoff.Stalled(before)) { stop="tx_stall"; break; }
                if(large && before>=retry_deadline_us) { stop="reply_reserve"; break; }
                if(stop_requested.load(std::memory_order_acquire) ||
                    (packets%4==0 && context.generation!=stackchan::stage1::PerceptionGeneration())) {
                    stop="policy_change"; error=ECANCELED; break;
                }
                if(!stackchan::stage1::IsPerceptionFresh(static_cast<uint32_t>(before/1000),
                                                       static_cast<uint32_t>(context.started_us/1000), max_age_ms)) {
                    stop="image_age"; break;
                }
                const auto n=send(fd_,packet,size,MSG_DONTWAIT);
                const int send_error=n<0?errno:EIO;
                const auto finished=esp_timer_get_time();
                const auto api_us=static_cast<uint32_t>(finished-before);
                pacer_.AccountApi(api_us);
                const bool enqueued=n==static_cast<ssize_t>(size);
                if(enqueued) { ++packets; pacer_.OnSent(); backoff.Sent(); return true; }
                error=send_error;
                if(!LocalPressure(error)) { stop="send_error"; return false; }
                // EINTR alone is not evidence of congestion.
                if(error!=EINTR) { pacer_.OnPressure(); backoff.Pressure(finished); }
                ++pressure;
                const auto wait_started=esp_timer_get_time();
                retry_wait_.WaitUntil(large ? retry_deadline_us : backoff.Deadline(retry_deadline_us),
                                      large ? 1000 : backoff.DelayUs());
                const auto wait_finished=esp_timer_get_time();
                const auto waited_us=static_cast<uint32_t>(wait_finished-wait_started);
                pacer_.AccountWait(waited_us);
            }
            if(!error) error=ETIMEDOUT;
            return false;
        };
    const bool sent=stackchan::rtp_jpeg::Packetize(compressed,metadata,session_,stamp,sequence_,send_packet);
    if(!sent && std::strcmp(stop,"tx_stall")==0)
        tx_resume_us_=esp_timer_get_time()+transport::LocalBackoff::kCooldownUs;
    if(!sent) {
        if (large) large_gate_.Dropped(context.generation, esp_timer_get_time() +
            stackchan::perception_rate::IntervalUs(stackchan::stage1::SettingsManager::PerceptionFps()));
        if(std::strcmp(stop,"policy_change")!=0) {
            constexpr uint32_t internal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
            constexpr uint32_t dma=MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA;
            ESP_LOGW(kTag,"[TRACK_RTP] drop frame=%lu packets=%u pressure=%u errno=%d send_ms=%lu stop=%s internal=%u largest=%u dma=%u dma_largest=%u",
                     context.frame,packets,pressure,error,static_cast<unsigned long>((esp_timer_get_time()-started)/1000),stop,
                     static_cast<unsigned>(heap_caps_get_free_size(internal)),
                     static_cast<unsigned>(heap_caps_get_largest_free_block(internal)),
                     static_cast<unsigned>(heap_caps_get_free_size(dma)),
                     static_cast<unsigned>(heap_caps_get_largest_free_block(dma)));
        }
        // Packet loss/congestion is not a conversation disconnect.
        if(error==EBADF || error==ENOTSOCK) { Fail(); return SendResult::Disconnected; }
        return SendResult::Dropped;
    }
    stop="ok";
    contexts_[context.frame%contexts_.size()]=context;
    // Poll replies in the existing worker before taking another large image.
    // A missing reply cannot block past the original freshness deadline.
    if (large) large_gate_.Sent(context.frame,context.generation,image_deadline_us);
    return SendResult::Sent;
}

bool PerceptionStream::Take(Result& result)
{
    if(!Connected()) return false;
    char buffer[kResponseLimit+1];
    unsigned long newest=0;
    // Bound work per iteration; select the latest valid reply, not a FIFO.
    for(int i=0;i<8;++i) {
        const auto size=recv(fd_,buffer,sizeof(buffer),MSG_DONTWAIT);
        if(size<=0) break;
        if(static_cast<size_t>(size)>kResponseLimit) continue;
        cJSON* root=cJSON_ParseWithLength(buffer,static_cast<size_t>(size));
        const cJSON* frame=root?cJSON_GetObjectItemCaseSensitive(root,"frame"):nullptr;
        const cJSON* session=root?cJSON_GetObjectItemCaseSensitive(root,"session"):nullptr;
        const double number=cJSON_IsNumber(frame)?frame->valuedouble:0;
        const bool range=number>=1 && number<=4294967295.0;
        const auto id=range?static_cast<unsigned long>(number):0UL;
        const bool valid=range && number==static_cast<double>(id) && cJSON_IsNumber(session) &&
                         session->valuedouble==static_cast<double>(session_);
        if(valid) {
            const auto& context=contexts_[id%contexts_.size()];
            if(context.frame==id) {
                if(id>newest) {
                    result.context=context;
                    if (context.test.revision) {
                        const auto* revision=cJSON_GetObjectItemCaseSensitive(root,"test_revision");
                        if (cJSON_IsNumber(revision) && revision->valuedouble==context.test.revision)
                            result.vision=stackchan::perception::ReadVision(root,context.request_gaze,
                                context.test.face_follow/100.0f,context.test.Face(),context.test.Body());
                        else result.vision={}; // Old/incompatible server must never drive the test servos.
                    } else {
                        // Follow thresholds belong to the exact server inference
                        // snapshot. Legacy servers omit them and use old defaults.
                        float face=0,body=0;
                        if(stackchan::perception::JsonNumber(cJSON_GetObjectItemCaseSensitive(root,"face_follow"),1,100,face) &&
                           stackchan::perception::JsonNumber(cJSON_GetObjectItemCaseSensitive(root,"body_follow"),1,100,body)) {
                            result.context.test.face_follow=static_cast<uint8_t>(face);
                            result.context.test.body_follow=static_cast<uint8_t>(body);
                        }
                        result.vision=stackchan::perception::ReadVision(root,context.request_gaze,
                            result.context.test.face_follow/100.0f);
                    }
                    newest=id;
                }
            }
        }
        cJSON_Delete(root);
    }
    if(!newest) return false;
    large_gate_.Received(newest);
    for(auto& context:contexts_) if(context.frame<=newest) context.frame=0;
    return true;
}

bool PerceptionStream::SendControl(const char* prefix,const char* monitor)
{
    if(!Connected()) return false;
    const std::string message=std::string(prefix)+monitor;
    return send(fd_,message.data(),message.size(),MSG_DONTWAIT)==static_cast<ssize_t>(message.size());
}

bool PerceptionStream::ReportDecision(const char* monitor)
{
    if(!Connected()) return false;
    // Best effort: the next frame repeats the exact previous decision.
    SendControl("D,",monitor);
    return true;
}
