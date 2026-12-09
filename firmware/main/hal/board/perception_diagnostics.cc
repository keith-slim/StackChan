#include "perception_diagnostics.h"
#include <esp_log.h>
#include <esp_timer.h>

namespace stackchan::perception_diag {
namespace {
constexpr char kTag[]="PerceptionDiag";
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
    if(!final && now-start_us_<5000000) return;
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
}
