#pragma once
// RFC 3550 RTP header with StackChan metadata extension.
// Pixel-format helpers validate uncompressed camera input to JPEG encoding.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace stackchan::rtp {
constexpr size_t kMaxPacket = 1440; // IPv4 UDP, below a 1500-byte MTU.
constexpr uint16_t kExtensionProfile = 0x5343;
constexpr uint32_t Fourcc(char a, char b, char c, char d) {
    return uint32_t(uint8_t(a)) | (uint32_t(uint8_t(b)) << 8) |
           (uint32_t(uint8_t(c)) << 16) | (uint32_t(uint8_t(d)) << 24);
}
constexpr uint32_t kUyvy = Fourcc('U','Y','V','Y');
constexpr uint32_t kYuyv = Fourcc('Y','U','Y','V');
constexpr uint32_t kRgb = Fourcc('R','G','B','3');
inline void Put16(uint8_t* p, uint16_t v) { p[0]=v>>8; p[1]=v; }
inline void Put32(uint8_t* p, uint32_t v) { Put16(p,v>>16); Put16(p+2,v); }
inline void WriteHeader(uint8_t* packet,uint8_t pt,bool marker,uint32_t seq,uint32_t stamp,
                        uint32_t ssrc,const char* meta,size_t nmeta,size_t padded) {
    packet[0]=0x90; // RTP V2, extension present, no CSRC/padding
    packet[1]=pt | (marker?0x80:0);
    Put16(packet+2,seq); Put32(packet+4,stamp); Put32(packet+8,ssrc);
    Put16(packet+12,kExtensionProfile); Put16(packet+14,padded/4);
    std::memset(packet+16,0,padded); std::memcpy(packet+16,meta,nmeta);
}
inline bool Supported(int w, int h, uint32_t fmt, size_t bytes) {
    if (w <= 0 || h <= 0 || w > 640 || h > 640 || w*h > 640*480) return false;
    if (fmt == kRgb) return bytes == size_t(w)*h*3;
    return (fmt == kUyvy || fmt == kYuyv) && !(w%2) && bytes == size_t(w)*h*2;
}

} // namespace stackchan::rtp
