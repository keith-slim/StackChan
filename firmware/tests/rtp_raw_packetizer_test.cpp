#include <hal/board/rtp_raw_packetizer.h>
#include <cassert>
#include <vector>
using namespace stackchan::rtp_raw;
unsigned get16(const uint8_t* p){return unsigned(p[0])*256+p[1];}
int main(){
    std::vector<uint8_t> image(320*240*2), restored(image.size());
    for(size_t i=0;i<image.size();++i) image[i]=uint8_t(i);
    uint32_t seq=65535; unsigned packets=0, markers=0;
    const char* meta="dc:b4:d9:77:14:70,123,1,0,search,0.0,0,0,320,240,1498831189,0";
    assert(Packetize(image.data(),image.size(),320,240,kUyvy,meta,123,456,seq,
      [&](const uint8_t* p,size_t n){
        assert(n<=kMaxPacket && p[0]==0x90 && (p[1]&127)==96);
        assert(get16(p+12)==kExtensionProfile);
        const size_t ext=16+get16(p+14)*4;
        assert((get16(p+ext)<<16 | get16(p+2))==65535+packets);
        assert(std::memcmp(p+16,meta,std::strlen(meta))==0);
        size_t h=ext+2, d=h; bool more;
        do {more=get16(p+d+4)&0x8000;d+=6;}while(more);
        do {
          const auto len=get16(p+h),line=get16(p+h+2),offset=get16(p+h+4);
          more=offset&0x8000;
          assert(d+len<=n && line*640+(offset&32767)*2+len<=restored.size());
          std::memcpy(restored.data()+line*640+(offset&32767)*2,p+d,len);
          h+=6;d+=len;
        }while(more);
        assert(d==n);
        markers+=(p[1]&128)!=0; ++packets; return true;
      }));
    assert(restored==image && markers==1 && packets>=120 && packets<250);
    unsigned attempts=0;
    assert(!Packetize(image.data(),image.size(),320,240,kUyvy,meta,123,457,seq,
        [&](const uint8_t*,size_t){++attempts;return false;}));
    assert(attempts==1);
    uint8_t yuyv[]={10,20,30,40};
    assert(Packetize(yuyv,4,2,1,kYuyv,meta,123,458,seq,
        [](const uint8_t* p,size_t n){return p[n-4]==20&&p[n-3]==10&&p[n-2]==40&&p[n-1]==30;}));
}
