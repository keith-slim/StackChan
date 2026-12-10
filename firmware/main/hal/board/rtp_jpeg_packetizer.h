#pragma once
// RFC 2435 baseline RTP/JPEG, explicit quantization tables, no restart interval.
#include "rtp_header.h"
#include <array>

namespace stackchan::rtp_jpeg {
constexpr uint32_t kFourcc = rtp::Fourcc('M','J','P','G');
constexpr uint8_t kPayloadType = 26;
constexpr size_t kMaxScan = 1024*1024;
struct Frame {
    const uint8_t* scan = nullptr;
    size_t size = 0;
    int width = 0, height = 0;
    uint8_t type = 0;
    std::array<uint8_t,128> tables{};
};
inline uint16_t Get16(const uint8_t* p) { return uint16_t(p[0])<<8 | p[1]; }
// RFC 2435 types 0/1 imply the four standard JPEG Huffman tables.
// Check each table's length and fingerprint before stripping JPEG headers.
inline bool StandardHuffman(const uint8_t* p,size_t n,unsigned& mask) {
    while(n) {
        if(n<17) return false;
        size_t count=0;
        for(unsigned i=1;i<=16;++i) count+=p[i];
        const size_t len=17+count;
        if(len>n) return false;
        unsigned bit; uint32_t expected;
        switch(p[0]) {
        case 0x00: bit=1; expected=0x8c4fcf27; if(len!=29)return false; break;
        case 0x10: bit=2; expected=0x6569be85; if(len!=179)return false; break;
        case 0x01: bit=4; expected=0x3dceacbc; if(len!=29)return false; break;
        case 0x11: bit=8; expected=0xaa231d1c; if(len!=179)return false; break;
        default: return false;
        }
        uint32_t hash=2166136261u;
        for(size_t i=0;i<len;++i) hash=(hash^p[i])*16777619u;
        if(hash!=expected || (mask&bit)) return false;
        mask|=bit; p+=len; n-=len;
    }
    return true;
}
// Entropy-coded baseline JPEG permits only stuffed FF 00 bytes here.
// Use libc's bounded search instead of a byte-at-a-time loop over PSRAM.
inline bool ValidScan(const uint8_t* scan,size_t bytes) {
    while(bytes) {
        const auto* marker=static_cast<const uint8_t*>(std::memchr(scan,0xff,bytes));
        if(!marker) return true;
        const size_t remaining=bytes-static_cast<size_t>(marker-scan);
        if(remaining<2 || marker[1]!=0) return false;
        scan=marker+2; bytes=remaining-2;
    }
    return true;
}
inline bool Parse(const uint8_t* data,size_t bytes,int width,int height,Frame& result) {
    result={};
    if(!data || bytes<4 || bytes>kMaxScan || Get16(data)!=0xffd8 ||
       width<=0 || height<=0 || width>640 || height>640 || width*height>640*480 ||
       width%8 || height%8) return false;
    Frame f{}; f.width=width; f.height=height;
    unsigned qt=0, ht=0;
    bool sof=false;
    std::array<uint8_t,3> ids{};
    size_t pos=2;
    while(pos+4<=bytes) {
        if(data[pos++]!=0xff) return false;
        while(pos<bytes && data[pos]==0xff) ++pos;
        if(pos+3>bytes) return false;
        const uint8_t marker=data[pos++];
        const size_t len=Get16(data+pos);
        if(len<2 || len>bytes-pos) return false;
        const uint8_t* p=data+pos+2;
        size_t n=len-2; pos+=len;
        if(marker==0xdb) {
            while(n) {
                if(n<65 || p[0]>1 || (qt&(1u<<p[0]))) return false;
                for(unsigned i=1;i<=64;++i) if(!p[i]) return false;
                std::memcpy(f.tables.data()+64*p[0],p+1,64);
                qt|=1u<<p[0]; p+=65; n-=65;
            }
        } else if(marker==0xc4) {
            if(!StandardHuffman(p,n,ht)) return false;
        } else if(marker==0xc0) {
            if(sof || n!=15 || p[0]!=8 || Get16(p+1)!=height || Get16(p+3)!=width ||
               p[5]!=3 || (p[7]!=0x21 && p[7]!=0x22) || p[8]!=0 ||
               p[10]!=0x11 || p[11]!=1 || p[13]!=0x11 || p[14]!=1) return false;
            ids={p[6],p[9],p[12]};
            if(ids[0]==ids[1] || ids[0]==ids[2] || ids[1]==ids[2]) return false;
            f.type=p[7]==0x22?1:0; sof=true;
        } else if(marker==0xda) {
            if(!sof || qt!=3 || ht!=15 || n!=10 || p[0]!=3 ||
               p[1]!=ids[0] || p[2]!=0 || p[3]!=ids[1] || p[4]!=0x11 ||
               p[5]!=ids[2] || p[6]!=0x11 || p[7]!=0 || p[8]!=63 || p[9]!=0 ||
               bytes-pos<=2 || Get16(data+bytes-2)!=0xffd9) return false;
            f.scan=data+pos; f.size=bytes-pos-2;
            if(!ValidScan(f.scan,f.size)) return false;
            result=f; return true;
        } else if(!((marker>=0xe0 && marker<=0xef) || marker==0xfe)) {
            return false;
        }
    }
    return false;
}
template<class Send>
bool Packetize(const Frame& f,const char* meta,uint32_t ssrc,uint32_t stamp,uint32_t& seq,Send&& send) {
    if(!f.scan || !f.size || f.size>kMaxScan || !meta || f.type>1 ||
       f.width<=0 || f.height<=0 || f.width>640 || f.height>640 || f.width*f.height>640*480 ||
       f.width%8 || f.height%8) return false;
    const size_t nmeta=std::strlen(meta),padded=(nmeta+3)&~size_t(3);
    if(!nmeta || nmeta>192) return false;
    const size_t fixed=16+padded;
    uint8_t packet[rtp::kMaxPacket];
    for(size_t offset=0;offset<f.size;) {
        const size_t header=fixed+8+(offset==0?132:0);
        const size_t chunk=std::min(f.size-offset,sizeof(packet)-header);
        rtp::WriteHeader(packet,kPayloadType,offset+chunk==f.size,seq++,stamp,ssrc,meta,nmeta,padded);
        uint8_t* p=packet+fixed;
        p[0]=0; p[1]=offset>>16; p[2]=offset>>8; p[3]=offset;
        p[4]=f.type; p[5]=255; p[6]=f.width/8; p[7]=f.height/8;
        if(!offset) {
            p[8]=0; p[9]=0; rtp::Put16(p+10,128);
            std::memcpy(p+12,f.tables.data(),f.tables.size());
        }
        std::memcpy(packet+header,f.scan+offset,chunk);
        if(!send(packet,header+chunk)) return false;
        offset+=chunk;
    }
    return true;
}
} // namespace stackchan::rtp_jpeg
