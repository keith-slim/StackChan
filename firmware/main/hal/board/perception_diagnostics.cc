#include "perception_diagnostics.h"
#include <sdkconfig.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <new>

namespace stackchan::perception_diag {
namespace {
constexpr char kTag[]="PerceptionDiag";
constexpr const char* kNames[]={"IDLE0","IDLE1","wifi","tiT","audio_input","audio_output","opus_codec","perception","main"};
constexpr size_t kCount=sizeof(kNames)/sizeof(kNames[0]);
constexpr size_t kCapacity=80;
struct Counter {
    TaskHandle_t handle=nullptr;
    UBaseType_t number=0;
    uint32_t runtime=0;
};
}
void FrameStats::Begin() {
    if(start_us_<0) start_us_=esp_timer_get_time();
}
void FrameStats::Jpeg(unsigned quality,unsigned bytes,unsigned elapsed,unsigned process,
                      unsigned copy,unsigned reuse,bool ok,unsigned mode,bool fallback) {
    Begin();
    quality_=quality;
    fallback_+=fallback;
    if(ok) {
        dual_+=mode==1; block_+=mode==2;
        jpeg_.Add(elapsed); process_.Add(process); jpeg_copy_.Add(copy); scan_.Add(bytes);
        if((reuse&3)==3) ++reused_;
    } else ++jpeg_fail_;
}
void FrameStats::Send(bool ok,bool policy,unsigned capture,unsigned send,unsigned copy,unsigned discard,
                      unsigned wait_us,unsigned buffer_us,bool prefetched,bool zero_copy) {
    Begin();
    if(policy) ++policy_;
    else if(!ok) ++dropped_;
    else ++sent_;
    discarded_+=discard;
    if(ok) {
        capture_.Add(capture); capture_copy_.Add(copy); send_.Add(send);
        dq_.Add(wait_us); buffer_.Add(buffer_us); prefetched_+=prefetched; zero_copy_+=zero_copy;
    }
}
void FrameStats::Result(bool usable,bool face,bool body,unsigned age) {
    Begin();
    if(!usable) { ++rejected_; return; }
    ++usable_; age_.Add(age);
    if(face) ++face_;
    else if(body) ++body_;
    else ++none_;
}
void FrameStats::Receive(unsigned elapsed_us) {
    Begin(); rx_.Add(elapsed_us);
}
void FrameStats::Report(bool final) {
    if(start_us_<0) return;
    const auto now=esp_timer_get_time();
    if(!final && now-start_us_<1000000) return;
    const auto span=static_cast<unsigned long>((now-start_us_)/1000);
    if(jpeg_.count || jpeg_fail_)
        ESP_LOGI(kTag,"[TRACK_JPEG_SUM] span=%lu n=%u fail=%u q=%u enc_avg=%u enc_max=%u proc_us=%u copy_us=%u scan_avg=%u scan_max=%u reuse=%u final=%d dual=%u block=%u fb=%u",
            span,jpeg_.count,jpeg_fail_,quality_,jpeg_.Mean(),jpeg_.max,process_.Mean(),jpeg_copy_.Mean(),scan_.Mean(),scan_.max,reused_,final,dual_,block_,fallback_);
    if(sent_ || dropped_ || policy_)
        ESP_LOGI(kTag,"[TRACK_SEND_SUM] span=%lu ok=%u drop=%u policy=%u cap_avg=%u cap_max=%u copy_avg=%u send_avg=%u send_max=%u discard=%u final=%d dq_us=%u buf_us=%u pre=%u zero=%u",
            span,sent_,dropped_,policy_,capture_.Mean(),capture_.max,capture_copy_.Mean(),send_.Mean(),send_.max,discarded_,final,dq_.Mean(),buffer_.Mean(),prefetched_,zero_copy_);
    if(usable_ || rejected_ || rx_.count)
        ESP_LOGI(kTag,"[TRACK_FRAME_SUM] span=%lu usable=%u reject=%u face=%u body=%u none=%u age_avg=%u age_max=%u rx_n=%u rx_us=%u rx_max=%u final=%d",
            span,usable_,rejected_,face_,body_,none_,age_.Mean(),age_.max,rx_.count,rx_.Mean(),rx_.max,final);
    *this={};
    // Retain the window boundary so rate calculations include the idle gap.
    if(!final) start_us_=now;
}
struct CpuSampler::Storage {
    TaskStatus_t tasks[kCapacity]{};
    Counter previous[kCount]{};
    uint32_t total=0;
    int state=-1;
    bool valid=false;
};
CpuSampler::~CpuSampler() {
    if(data_) { data_->~Storage(); heap_caps_free(data_); }
}
void CpuSampler::Poll(int state) {
    const int64_t now=esp_timer_get_time();
    const bool transition=state!=previous_state_;
    if(transition || now>=next_us_) {
        wifi_ps_type_t ps=WIFI_PS_NONE;
        const int actual=esp_wifi_get_ps(&ps)==ESP_OK?static_cast<int>(ps):-1;
        if(transition || actual!=previous_ps_) {
            ESP_LOGI(kTag,"[TRACK_WIFI] state=%d ps=%d",state,actual);
            previous_state_=state;
            previous_ps_=actual;
        }
    }
    if(now<next_us_) return;
    next_us_=now+1000000;
#if configUSE_TRACE_FACILITY && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetHandle
    if(!data_ && !allocation_failed_) {
        auto* memory=heap_caps_malloc(sizeof(Storage),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
        if(memory) data_=new(memory) Storage{};
        else {
            allocation_failed_=true;
            ESP_LOGW(kTag,"[TRACK_CPU] unavailable=psram");
        }
    }
    if(!data_) return;
    // Resolve only the named tasks. Do not dereference a snapshot's pcTaskName
    // pointer after the scheduler resumes: transient tasks may be deleted.
    TaskHandle_t handles[kCount]{};
    for(size_t i=0;i<kCount;++i) handles[i]=xTaskGetHandle(kNames[i]);
    configRUN_TIME_COUNTER_TYPE total=0;
    const auto count=uxTaskGetSystemState(data_->tasks,kCapacity,&total);
    if(!count) {
        data_->valid=false;
        ESP_LOGW(kTag,"[TRACK_CPU] unavailable=task_count capacity=%u",static_cast<unsigned>(kCapacity));
        return;
    }
    Counter current[kCount]{};
    for(size_t i=0;i<kCount;++i) {
        if(!handles[i]) continue;
        for(UBaseType_t j=0;j<count;++j) {
            const auto& t=data_->tasks[j];
            if(t.xHandle==handles[i]) {
                current[i]={t.xHandle,t.xTaskNumber,static_cast<uint32_t>(t.ulRunTimeCounter)};
                break;
            }
        }
    }
    const uint32_t elapsed=Delta(static_cast<uint32_t>(total),data_->total);
    if(data_->valid && elapsed) {
        long delta[kCount];
        for(size_t i=0;i<kCount;++i) {
            const auto& a=current[i];
            const auto& b=data_->previous[i];
            delta[i]=a.handle && a.handle==b.handle && a.number==b.number
                ?static_cast<long>(Delta(a.runtime,b.runtime)/1000):-1;
        }
        const auto busy=[&](size_t i)->int {
            if(delta[i]<0) return -1;
            return static_cast<int>(BusyTenths(Delta(current[i].runtime,data_->previous[i].runtime),elapsed));
        };
        ESP_LOGI(kTag,"[TRACK_CPU] state=%d>%d span_ms=%lu core0_x10=%d core1_x10=%d wifi_ms=%ld lwip_ms=%ld input_ms=%ld output_ms=%ld opus_ms=%ld tracking_ms=%ld main_ms=%ld",
            data_->state,state,static_cast<unsigned long>(elapsed/1000),busy(0),busy(1),
            delta[2],delta[3],delta[4],delta[5],delta[6],delta[7],delta[8]);
    }
    for(size_t i=0;i<kCount;++i) data_->previous[i]=current[i];
    data_->total=static_cast<uint32_t>(total);
    data_->state=state;
    data_->valid=true;
#else
    if(!allocation_failed_) {
        allocation_failed_=true;
        ESP_LOGW(kTag,"[TRACK_CPU] unavailable=runtime_stats_or_task_lookup");
    }
#endif
}
}
