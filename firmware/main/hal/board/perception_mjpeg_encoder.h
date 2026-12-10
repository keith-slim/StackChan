#pragma once
#include "rtp_jpeg_packetizer.h"
#include <esp_jpeg_enc.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <memory>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "perception_jpeg_memory_policy.h"

namespace stackchan::perception {
using JpegBuffer = std::unique_ptr<uint8_t,decltype(&heap_caps_free)>;

// One owner (the conversation perception worker). Output remains valid
// until Encode or Reset. Camera/SD locks must already have been released.
class MjpegEncoder {
public:
    struct Timing {
        unsigned long alloc_us=0, copy_us=0, open_us=0, process_us=0, parse_us=0;
        unsigned reuse=0; // bit 0: encoder, bit 1: output, bit 2: alignment buffer
        unsigned mode=0; // 0 mono, 1 reserved (legacy dual task), 2 internal block
        bool fallback=false;
    };
    MjpegEncoder()=default;
    ~MjpegEncoder() { Reset(); }
    MjpegEncoder(const MjpegEncoder&)=delete;
    MjpegEncoder& operator=(const MjpegEncoder&)=delete;

    bool Ready() const { return encoder_!=nullptr; }

    void Reset() {
        CloseEncoder();
        output_.reset(); aligned_.reset();
        output_capacity_=aligned_capacity_=0;
        fast_disabled_=false;
        next_block_probe_us_=0;
    }

    const char* Encode(const uint8_t* input,size_t bytes,int width,int height,
                       uint32_t format,int quality,rtp_jpeg::Frame& frame,Timing& timing) {
        frame={}; timing={};
        if(!input || !rtp::Supported(width,height,format,bytes) ||
           width%16 || height%16 || quality<1 || quality>100) return Failure("jpeg_format");

        const auto allocation_start=esp_timer_get_time();
        // The same bounded PSRAM capacity as the original encoder. Shrink
        // on resolution change rather than retaining the largest allocation.
        const size_t capacity=std::min(bytes+1024,rtp_jpeg::kMaxScan);
        bool output_reused=false, aligned_reused=false;
        if(!EnsureBuffer(output_,output_capacity_,capacity,output_reused)) {
            timing.alloc_us=Elapsed(allocation_start); return Failure("jpeg_out_alloc");
        }
        if(output_reused) timing.reuse|=2;
        const bool needs_alignment=reinterpret_cast<uintptr_t>(input)%16!=0;
        if(needs_alignment) {
            if(!EnsureBuffer(aligned_,aligned_capacity_,bytes,aligned_reused)) {
                timing.alloc_us=Elapsed(allocation_start); return Failure("jpeg_align_alloc");
            }
            if(aligned_reused) timing.reuse|=4;
        } else {
            aligned_.reset(); aligned_capacity_=0;
        }
        timing.alloc_us=Elapsed(allocation_start);
        if(needs_alignment) {
            const auto copy_start=esp_timer_get_time();
            std::memcpy(aligned_.get(),input,bytes); input=aligned_.get();
            timing.copy_us=Elapsed(copy_start);
        }

        // Probe optional modes only with headroom; do not reserve internal
        // image storage or create a high-priority codec task unconditionally.
        if(mode_!=Mono && !HasReserve()) {
            CloseEncoder();
            fast_disabled_=true;
            timing.fallback=true;
        }
        const auto open_start=esp_timer_get_time();
        const bool same=encoder_ && width_==width && height_==height &&
            format_==format && quality_==quality;
        // Reconsider only at complete-frame boundaries, at most every five
        // seconds. Don't disturb a healthy mono encoder without an actual
        // optional allocation and the existing reserve.
        bool reopened=false;
        if(kEnableInternalBlock && same && mode_==Mono && !fast_disabled_ &&
           open_start>=next_block_probe_us_) {
            next_block_probe_us_=open_start+5000000;
            const size_t needed=jpeg_memory::BlockBytes(width,height,bytes);
            auto scratch=AllocateBlock(needed);
            if(scratch) {
                CloseEncoder();
                if(!Open(width,height,format,quality,bytes,false)) {
                    scratch.reset();
                    if(!Open(width,height,format,quality,bytes,false))
                        return Failure("jpeg_open");
                } else {
                    AdoptBlock(scratch,needed);
                }
                reopened=true;
            }
        }
        if(same && encoder_) {
            if(!reopened) timing.reuse|=1;
        } else {
            CloseEncoder();
            if(!Open(width,height,format,quality,bytes,kEnableInternalBlock && !fast_disabled_)) {
                timing.open_us=Elapsed(open_start); return Failure("jpeg_open");
            }
        }
        timing.open_us=Elapsed(open_start);
        for(unsigned attempt=0;attempt<2;++attempt) {
            int size=0;
            const auto process_start=esp_timer_get_time();
            bool encoded;
            {
                EncodePriority priority(width==320 && height==240);
                encoded=Process(input,bytes,size);
            }
            timing.process_us+=Elapsed(process_start);
            const auto parse_start=esp_timer_get_time();
            const bool parsed=encoded && size>0 && static_cast<size_t>(size)<=output_capacity_ &&
                rtp_jpeg::Parse(output_.get(),size,width,height,frame);
            timing.parse_us+=Elapsed(parse_start);
            if(parsed) {
                timing.mode=mode_;
                return nullptr;
            }
            if(mode_==Mono) return Failure(encoded?"jpeg_rfc2435":"jpeg_encode");
            // Retry once with the established mono codec, never reduce quality.
            ESP_LOGW("PerceptionStream","[TRACK_JPEG_MODE] fallback=%u reason=encode",static_cast<unsigned>(mode_));
            CloseEncoder();
            fast_disabled_=true;
            timing.fallback=true;
            timing.reuse&=~1u;
            const auto retry_open=esp_timer_get_time();
            if(!Open(width,height,format,quality,bytes,false)) return Failure("jpeg_open");
            timing.open_us+=Elapsed(retry_open);
        }
        return Failure("jpeg_encode");
    }

private:
    // Keep the conversation worker below servo/audio output (4), Opus (5)
    // and input (8). Only the synchronous codec call is boosted; capture,
    // allocation, network, parsing and all other work retain priority 2.
    class EncodePriority {
    public:
        explicit EncodePriority(bool qvga) : previous_(uxTaskPriorityGet(nullptr)),
            changed_(qvga && previous_ == 2) {
            if(changed_) vTaskPrioritySet(nullptr,3);
        }
        ~EncodePriority() { if(changed_) vTaskPrioritySet(nullptr,previous_); }
        EncodePriority(const EncodePriority&)=delete;
        EncodePriority& operator=(const EncodePriority&)=delete;
    private:
        UBaseType_t previous_;
        bool changed_;
    };
    // A/B trial: the internal staging path reduced measured throughput.
    // Keep mono encoding, scoped priority and PSRAM alignment unchanged.
    static constexpr bool kEnableInternalBlock=false;
    enum Mode : unsigned { Mono=0, Block=2 };
    static constexpr uint32_t kInternal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
    static jpeg_memory::Available Available() {
        constexpr uint32_t dma=MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA;
        return {heap_caps_get_free_size(kInternal),heap_caps_get_largest_free_block(kInternal),
            heap_caps_get_free_size(dma),heap_caps_get_largest_free_block(dma)};
    }
    static bool HasReserve() { return jpeg_memory::HasReserve(Available()); }
    static JpegBuffer AllocateBlock(size_t bytes) {
        JpegBuffer scratch(nullptr,&heap_caps_free);
        if(!bytes || !jpeg_memory::CanStage(Available(),bytes)) return scratch;
        // S3 SIMD needs 16-byte alignment; 64 also matches the data cache line.
        scratch.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(64,bytes,kInternal)));
        if(scratch && !HasReserve()) scratch.reset();
        return scratch;
    }
    void AdoptBlock(JpegBuffer& scratch,size_t needed) {
        if(!scratch || !HasReserve() || jpeg_enc_get_block_size(encoder_)!=static_cast<int>(needed)) return;
        block_=std::move(scratch); block_size_=static_cast<int>(needed); mode_=Block;
        ESP_LOGI("PerceptionStream","[TRACK_JPEG_MODE] mode=2 block=%d internal=%u largest=%u",
            block_size_,static_cast<unsigned>(heap_caps_get_free_size(kInternal)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(kInternal)));
    }
    bool Open(int width,int height,uint32_t format,int quality,size_t bytes,bool allow_fast) {
        jpeg_enc_config_t cfg=DEFAULT_JPEG_ENC_CONFIG();
        cfg.width=width; cfg.height=height;
        cfg.src_type=format==rtp::kUyvy?JPEG_PIXEL_FORMAT_CbYCrY:
                     format==rtp::kYuyv?JPEG_PIXEL_FORMAT_YCbYCr:JPEG_PIXEL_FORMAT_RGB888;
        cfg.subsampling=JPEG_SUBSAMPLE_420;
        cfg.quality=static_cast<uint8_t>(quality);
        cfg.task_enable=false;
        // Allocate the optional contiguous block before the codec's small
        // allocations can fragment the heap. Never keep it at the expense
        // of a working mono codec or the existing audio/DMA reserve.
        const size_t needed=allow_fast ? jpeg_memory::BlockBytes(width,height,bytes) : 0;
        auto scratch=AllocateBlock(needed);
        jpeg_enc_handle_t opened=nullptr;
        auto rc=jpeg_enc_open(&cfg,&opened);
        if(rc!=JPEG_ERR_OK || !opened) {
            if(!scratch) return false;
            scratch.reset();
            opened=nullptr;
            if(jpeg_enc_open(&cfg,&opened)!=JPEG_ERR_OK || !opened) return false;
        }
        encoder_=opened; mode_=Mono;
        AdoptBlock(scratch,needed);
        scratch.reset();
        next_block_probe_us_=esp_timer_get_time()+5000000;
        width_=width; height_=height; format_=format; quality_=quality;
        ESP_LOGI("PerceptionStream","[TRACK_JPEG_MODE] mode=%u width=%d height=%d internal=%u largest=%u",
            static_cast<unsigned>(mode_),width,height,
            static_cast<unsigned>(heap_caps_get_free_size(kInternal)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(kInternal)));
        return true;
    }
    bool Process(const uint8_t* input,size_t bytes,int& size) {
        if(mode_!=Block)
            return jpeg_enc_process(encoder_,input,static_cast<int>(bytes),output_.get(),
                static_cast<int>(output_capacity_),&size)==JPEG_ERR_OK;
        for(size_t offset=0;offset<bytes;offset+=block_size_) {
            std::memcpy(block_.get(),input+offset,block_size_);
            const auto rc=jpeg_enc_process_with_block(encoder_,block_.get(),block_size_,
                output_.get(),static_cast<int>(output_capacity_),&size);
            if(offset+block_size_==bytes) return rc==JPEG_ERR_OK;
            if(rc<=JPEG_ERR_OK) return false;
        }
        return false;
    }
    static unsigned long Elapsed(int64_t start) {
        return static_cast<unsigned long>(esp_timer_get_time()-start);
    }
    static bool EnsureBuffer(JpegBuffer& buffer,size_t& current,size_t required,bool& reused) {
        reused=buffer && current==required;
        if(reused) return true;
        buffer.reset(); current=0;
        constexpr uint32_t caps=MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT;
        buffer.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(64,required,caps)));
        if(!buffer) return false;
        current=required;
        return true;
    }
    void CloseEncoder() {
        if(encoder_) jpeg_enc_close(encoder_);
        encoder_=nullptr;
        block_.reset(); block_size_=0; mode_=Mono;
    }
    const char* Failure(const char* reason) {
        // Do not reuse partially written or failed encoder state.
        Reset(); fast_disabled_=true; return reason;
    }

    Mode mode_=Mono;
    bool fast_disabled_=false;
    int64_t next_block_probe_us_=0;
    int block_size_=0;
    JpegBuffer block_{nullptr,&heap_caps_free};
    jpeg_enc_handle_t encoder_=nullptr;
    int width_=0,height_=0,quality_=0;
    uint32_t format_=0;
    JpegBuffer output_{nullptr,&heap_caps_free}, aligned_{nullptr,&heap_caps_free};
    size_t output_capacity_=0, aligned_capacity_=0;
};
} // namespace stackchan::perception
