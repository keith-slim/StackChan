#pragma once
#include "stackchan_camera.h"
#include "rtp_jpeg_packetizer.h"
#include <esp_jpeg_enc.h>
#include <esp_heap_caps.h>
#include <memory>

namespace stackchan::perception {
using JpegBuffer = std::unique_ptr<uint8_t,decltype(&heap_caps_free)>;
// CaptureRaw has transferred the allocation and released camera/SD locks.
// One task, bounded PSRAM buffers, no extra camera fd.
inline const char* EncodeMjpeg(const StackChanCamera::RawFrame& raw,int quality,
                               JpegBuffer& output,rtp_jpeg::Frame& frame) {
    if(!raw.data || !rtp_raw::Supported(raw.width,raw.height,raw.format,raw.size) ||
       raw.width%16 || raw.height%16 || quality<1 || quality>100) return "jpeg_format";
    jpeg_enc_config_t cfg=DEFAULT_JPEG_ENC_CONFIG();
    cfg.width=raw.width; cfg.height=raw.height;
    cfg.src_type=raw.format==rtp_raw::kUyvy?JPEG_PIXEL_FORMAT_CbYCrY:
                 raw.format==rtp_raw::kYuyv?JPEG_PIXEL_FORMAT_YCbYCr:JPEG_PIXEL_FORMAT_RGB888;
    cfg.subsampling=JPEG_SUBSAMPLE_420;
    cfg.quality=static_cast<uint8_t>(quality); cfg.task_enable=false;
    constexpr uint32_t caps=MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT;
    const auto* input=raw.data.get();
    JpegBuffer aligned(nullptr,&heap_caps_free);
    if(reinterpret_cast<uintptr_t>(input)%16) {
        aligned.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(16,raw.size,caps)));
        if(!aligned) return "jpeg_align_alloc";
        std::memcpy(aligned.get(),input,raw.size); input=aligned.get();
    }
    const size_t capacity=std::min(raw.size+1024,rtp_jpeg::kMaxScan);
    output.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(16,capacity,caps)));
    if(!output) return "jpeg_out_alloc";
    jpeg_enc_handle_t encoder=nullptr;
    if(jpeg_enc_open(&cfg,&encoder)!=JPEG_ERR_OK) return "jpeg_open";
    int size=0;
    const auto rc=jpeg_enc_process(encoder,input,static_cast<int>(raw.size),output.get(),
                                   static_cast<int>(capacity),&size);
    jpeg_enc_close(encoder);
    if(rc!=JPEG_ERR_OK || size<=0 || static_cast<size_t>(size)>capacity) return "jpeg_encode";
    if(!rtp_jpeg::Parse(output.get(),size,raw.width,raw.height,frame)) return "jpeg_rfc2435";
    return nullptr;
}
} // namespace stackchan::perception
