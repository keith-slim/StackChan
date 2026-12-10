#pragma once
#include "rtp_jpeg_packetizer.h"
#include <esp_jpeg_enc.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <memory>
#include <esp_log.h>

namespace stackchan::perception {
using JpegBuffer = std::unique_ptr<uint8_t,decltype(&heap_caps_free)>;

// One owner (the conversation perception worker). Output remains valid
// until Encode or Reset. Camera/SD locks must already have been released.
class MjpegEncoder {
public:
    struct Timing {
        unsigned long copy_us=0, process_us=0;
        unsigned reuse=0; // bit 0: encoder, bit 1: output, bit 2: alignment buffer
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
    }

    const char* Encode(const uint8_t* input,size_t bytes,int width,int height,
                       uint32_t format,int quality,rtp_jpeg::Frame& frame,Timing& timing) {
        frame={}; timing={};
        if(!input || !rtp::Supported(width,height,format,bytes) ||
           width%16 || height%16 || quality<1 || quality>100) return Failure("jpeg_format");

        // The same bounded PSRAM capacity as the original encoder. Shrink
        // on resolution change rather than retaining the largest allocation.
        const size_t capacity=std::min(bytes+1024,rtp_jpeg::kMaxScan);
        bool output_reused=false, aligned_reused=false;
        if(!EnsureBuffer(output_,output_capacity_,capacity,output_reused)) {
            return Failure("jpeg_out_alloc");
        }
        if(output_reused) timing.reuse|=2;
        const bool needs_alignment=reinterpret_cast<uintptr_t>(input)%16!=0;
        if(needs_alignment) {
            if(!EnsureBuffer(aligned_,aligned_capacity_,bytes,aligned_reused)) {
                return Failure("jpeg_align_alloc");
            }
            if(aligned_reused) timing.reuse|=4;
        } else {
            aligned_.reset(); aligned_capacity_=0;
        }
        if(needs_alignment) {
            const auto copy_start=esp_timer_get_time();
            std::memcpy(aligned_.get(),input,bytes); input=aligned_.get();
            timing.copy_us=Elapsed(copy_start);
        }

        if(encoder_ && width_==width && height_==height &&
           format_==format && quality_==quality) {
            timing.reuse|=1;
        } else {
            CloseEncoder();
            if(!Open(width,height,format,quality)) return Failure("jpeg_open");
        }
        int size=0;
        const auto process_start=esp_timer_get_time();
        const bool encoded=jpeg_enc_process(encoder_,input,static_cast<int>(bytes),output_.get(),
            static_cast<int>(output_capacity_),&size)==JPEG_ERR_OK;
        timing.process_us=Elapsed(process_start);
        if(!encoded) return Failure("jpeg_encode");
        if(size<=0 || static_cast<size_t>(size)>output_capacity_ ||
           !rtp_jpeg::Parse(output_.get(),size,width,height,frame))
            return Failure("jpeg_rfc2435");
        if(Use422(width,height,format) && frame.type!=0) {
            frame={};
            return Failure("jpeg_sampling");
        }
        return nullptr;
    }

private:
    // Isolated trial: only native QVGA packed YUV422 input.
    // Leave VGA and RGB on the previously tested 4:2:0 configuration.
    static constexpr bool Use422(int width,int height,uint32_t format) {
        return width==320 && height==240 &&
            (format==rtp::kYuyv || format==rtp::kUyvy);
    }
    static constexpr uint32_t kInternal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
    bool Open(int width,int height,uint32_t format,int quality) {
        jpeg_enc_config_t cfg=DEFAULT_JPEG_ENC_CONFIG();
        cfg.width=width; cfg.height=height;
        cfg.src_type=format==rtp::kUyvy?JPEG_PIXEL_FORMAT_CbYCrY:
                     format==rtp::kYuyv?JPEG_PIXEL_FORMAT_YCbYCr:JPEG_PIXEL_FORMAT_RGB888;
        cfg.subsampling=Use422(width,height,format)?JPEG_SUBSAMPLE_422:JPEG_SUBSAMPLE_420;
        cfg.quality=static_cast<uint8_t>(quality);
        // The dual-task codec is deliberately disabled.
        cfg.task_enable=false;
        jpeg_enc_handle_t opened=nullptr;
        if(jpeg_enc_open(&cfg,&opened)!=JPEG_ERR_OK || !opened) return false;
        encoder_=opened;
        width_=width; height_=height; format_=format; quality_=quality;
        ESP_LOGI("PerceptionStream","[TRACK_JPEG_MODE] mode=0 sub=%u width=%d height=%d internal=%u largest=%u",
            Use422(width,height,format)?422u:420u,width,height,static_cast<unsigned>(heap_caps_get_free_size(kInternal)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(kInternal)));
        return true;
    }
    static unsigned long Elapsed(int64_t start) {
        return static_cast<unsigned long>(esp_timer_get_time()-start);
    }
    static bool EnsureBuffer(JpegBuffer& buffer,size_t& current,size_t required,bool& reused) {
        reused=buffer && current==required;
        if(reused) return true;
        buffer.reset(); current=0;
        constexpr uint32_t caps=MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT;
        buffer.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(16,required,caps)));
        if(!buffer) return false;
        current=required;
        return true;
    }
    void CloseEncoder() {
        if(encoder_) jpeg_enc_close(encoder_);
        encoder_=nullptr;
    }
    const char* Failure(const char* reason) {
        // Do not reuse partially written or failed encoder state.
        Reset(); return reason;
    }

    jpeg_enc_handle_t encoder_=nullptr;
    int width_=0,height_=0,quality_=0;
    uint32_t format_=0;
    JpegBuffer output_{nullptr,&heap_caps_free}, aligned_{nullptr,&heap_caps_free};
    size_t output_capacity_=0, aligned_capacity_=0;
};
} // namespace stackchan::perception
