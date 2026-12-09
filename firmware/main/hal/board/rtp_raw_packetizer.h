#pragma once
// RFC 3550 RTP + RFC 4175 progressive, 8-bit YCbCr 4:2:2 / RGB.
// Private RTP header extension carries StackChan metadata; the payload
// remains standard and can be depayloaded by ordinary RTP receivers.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace stackchan::rtp_raw {
constexpr size_t kMaxPacket = 1440; // IPv4 UDP, below a 1500-byte MTU.
constexpr uint8_t kPayloadType = 96;
constexpr uint16_t kExtensionProfile = 0x5343;
constexpr uint32_t Fourcc(char a, char b, char c, char d) {
    return uint32_t(uint8_t(a)) | (uint32_t(uint8_t(b)) << 8) |
           (uint32_t(uint8_t(c)) << 16) | (uint32_t(uint8_t(d)) << 24);
}
constexpr uint32_t kUyvy = Fourcc('U','Y','V','Y');
constexpr uint32_t kYuyv = Fourcc('Y','U','Y','V');
constexpr uint32_t kRgb = Fourcc('R','G','B','3');
constexpr uint32_t WireFormat(uint32_t fmt) { return fmt == kYuyv ? kUyvy : fmt; }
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

// A packet is self-describing, so even if the first datagram is lost the
// receiver can discard just this frame. All scan-line headers precede data.
template<class Send>
bool Packetize(const uint8_t* data, size_t bytes, int w, int h, uint32_t fmt,
               const char* meta, uint32_t ssrc, uint32_t stamp, uint32_t& seq,
               Send&& send) {
    if (!data || !meta || !Supported(w,h,fmt,bytes)) return false;
    const size_t nmeta=std::strlen(meta), padded=(nmeta+3)&~size_t(3);
    if (!nmeta || nmeta>192) return false;
    const size_t fixed=16+padded; // RTP + extension header and words
    const size_t group=fmt==kRgb?3:4, pixels=fmt==kRgb?1:2;
    const size_t linebytes=size_t(w)*group/pixels;
    struct Part { size_t start, len; uint16_t line, offset; };
    uint8_t packet[kMaxPacket];
    size_t pos=0;
    while (pos<bytes) {
        Part parts[2]{};
        size_t count=0, room=kMaxPacket-fixed-2;
        while (pos<bytes && count<2 && room>=6+group) {
            const size_t lineoff=pos%linebytes;
            const size_t n=std::min(linebytes-lineoff, ((room-6)/group)*group);
            if (!n) break;
            parts[count++]={pos,n,uint16_t(pos/linebytes),uint16_t(lineoff/group*pixels)};
            pos+=n; room-=6+n;
            if (pos%linebytes) break;
        }
        if (!count) return false;
        const uint32_t packetseq=seq++;
        WriteHeader(packet,kPayloadType,pos==bytes,packetseq,stamp,ssrc,meta,nmeta,padded);
        Put16(packet+fixed,packetseq>>16); // RFC 4175 extended sequence
        size_t header=fixed+2, out=header+count*6;
        for(size_t i=0;i<count;++i) {
            const auto& part=parts[i];
            Put16(packet+header,part.len); Put16(packet+header+2,part.line);
            Put16(packet+header+4,part.offset | (i+1<count?0x8000:0));
            header+=6;
            if (fmt==kYuyv) {
                // Y0 Cb Y1 Cr -> Cb Y0 Cr Y1; no color conversion or compression.
                for(size_t j=0;j<part.len;j+=4) {
                    const auto* p=data+part.start+j;
                    packet[out+j]=p[1]; packet[out+j+1]=p[0];
                    packet[out+j+2]=p[3]; packet[out+j+3]=p[2];
                }
            } else std::memcpy(packet+out,data+part.start,part.len);
            out+=part.len;
        }
        if (!send(packet,out)) return false; // Never resend a transmitted packet.
    }
    return true;
}
} // namespace stackchan::rtp_raw
