#include <hal/board/rtp_pacer.h>
#include <cassert>
using stackchan::perception::RtpPacer;
int main() {
    RtpPacer p;
    p.BeginFrame();
    assert(p.BurstLimit()==2 && p.GapUs()==1000);
    assert(p.BeforePacket()==0); p.OnSent();
    p.OnPressure(); p.AccountWait(1250);
    assert(p.BeforePacket()==0); p.OnSent();
    uint32_t credit=0;
    assert(p.BeforePacket(&credit)==0 && credit==1250 && p.BurstLimit()==1);
    p.OnSent();
    assert(p.BeforePacket()==1250);
    p.BeginFrame(); assert(p.BurstLimit()==1 && p.BeforePacket()==0);
    for(unsigned i=0;i<64;++i) { p.BeforePacket(); p.OnSent(); }
    p.BeginFrame(); assert(p.BurstLimit()==4 && p.GapUs()==500);
    p.Reset(); p.BeginFrame(); assert(p.BurstLimit()==2 && p.GapUs()==1000);
    p.AccountApi(400); p.AccountApi(800); p.AccountWait(200);
    p.OnSent(); p.OnSent();
    credit=0;
    assert(p.BeforePacket(&credit)==500 && credit==500);
    p.OnPressure();
    for(unsigned i=0;i<100;++i) p.OnPressure();
    assert(p.GapUs()==1250);
    p.AccountWait(50000);
    p.OnSent(); p.OnSent();
    assert(p.BeforePacket()==0 && p.BurstLimit()==1);
    p.OnSent(); assert(p.BeforePacket()==1250);
    p.AccountWait(50000); p.BeginFrame();
    p.OnSent(); assert(p.BeforePacket()==1250);
}
