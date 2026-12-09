#include <hal/board/rtp_raw_packetizer.h>
#include <hal/board/perception_transport_policy.h>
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
    // VGA payload is accepted without a protocol change.
    std::vector<uint8_t> vga(640*480*2), vga_restored(vga.size());
    for(size_t i=0;i<vga.size();++i) vga[i]=uint8_t(i);
    const char* vga_meta="dc:b4:d9:77:14:70,123,2,0,search,0.0,0,0,640,480,1498831189,0";
    unsigned vga_packets=0, vga_markers=0;
    assert(Packetize(vga.data(),vga.size(),640,480,kUyvy,vga_meta,123,459,seq,
        [&](const uint8_t* p,size_t n){
            assert(n<=kMaxPacket);
            size_t h=16+get16(p+14)*4+2, d=h;
            bool more;
            do {more=get16(p+d+4)&0x8000; d+=6;}while(more);
            do {
                const auto len=get16(p+h),line=get16(p+h+2),offset=get16(p+h+4);
                more=offset&0x8000;
                const size_t pos=size_t(line)*1280+(offset&32767)*2;
                assert(d+len<=n && pos+len<=vga_restored.size());
                std::memcpy(vga_restored.data()+pos,p+d,len);
                h+=6; d+=len;
            }while(more);
            assert(d==n);
            ++vga_packets; vga_markers+=(p[1]&128)!=0;
            return true;
        }));
    assert(vga_restored==vga && vga_markers==1 && vga_packets>400 && vga_packets<=480);
    using namespace stackchan::perception_transport;
    static_assert(BudgetUs(320,240)==150000);
    static_assert(BudgetUs(640,480)==600000);
    static_assert(AgeMs(320,240)==750);
    static_assert(AgeMs(640,480)==1200);
    static_assert(SendDeadline(200000,1201000,640,480)==800000);
    static_assert(SendDeadline(200000,751000,320,240)==350000);
    static_assert(SendDeadline(1100000,1201000,640,480)==1121000);
    static_assert(SendDeadline(1150000,1201000,640,480)<1150000);
    ReplyGate gate;
    gate.Sent(3,7,751000);
    assert(gate.Blocks(750999,7) && !gate.Blocks(751000,7) && !gate.Blocks(100,8));
    gate.Received(2); assert(gate.Blocks(100,7));
    gate.Received(3); assert(!gate.Blocks(100,7));
    gate.Dropped(7,1000); gate.Received(4);
    assert(gate.Blocks(999,7) && !gate.Blocks(1000,7));
    uint8_t yuyv[]={10,20,30,40};
    assert(Packetize(yuyv,4,2,1,kYuyv,meta,123,458,seq,
        [](const uint8_t* p,size_t n){return p[n-4]==20&&p[n-3]==10&&p[n-2]==40&&p[n-1]==30;}));
}
