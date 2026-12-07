#include <hal/board/rtp_pacer.h>
#include <cassert>
#include <iostream>
using stackchan::perception::RtpPacer;
static unsigned Frame(RtpPacer& p, unsigned count=120, unsigned retries=0,
                      bool complete=true, bool timing_ok=true) {
    p.BeginFrame();
    unsigned gaps=0;
    for(unsigned i=0;i<count;++i) {
        if(p.BeforePacket()) ++gaps;
        p.OnSent();
    }
    p.FinishFrame(complete,retries,timing_ok);
    return gaps;
}
int main() {
    RtpPacer p;
    assert(p.BurstPackets()==4 && p.GapUs()==1000);
    assert(Frame(p)==29 && p.BurstPackets()==4);
    Frame(p); Frame(p);
    assert(p.BurstPackets()==8 && p.GapUs()==1000);
    assert(Frame(p)==14);
    Frame(p); Frame(p);
    assert(p.BurstPackets()==12);
    for(int i=0;i<3;++i) Frame(p);
    assert(p.BurstPackets()==16 && p.GapUs()==1000);
    assert(Frame(p)==7);
    Frame(p); Frame(p);
    assert(p.GapUs()==750);
    for(int i=0;i<12;++i) Frame(p);
    assert(p.BurstPackets()==16 && p.GapUs()==500);
    p.BeginFrame();
    p.OnPressure();
    assert(p.BurstPackets()==12 && p.GapUs()==750);
    for(int i=0;i<100;++i) p.OnPressure();
    assert(p.BurstPackets()==12 && p.GapUs()==750);
    for(unsigned b=0;b<8;++b) {
        for(unsigned i=0;i<p.BurstPackets();++i) p.OnSent();
        assert(p.BeforePacket()==p.GapUs());
        p.OnPressure();
    }
    assert(p.BurstPackets()==4 && p.GapUs()==2000);
    p.FinishFrame(false,100,true);
    Frame(p); Frame(p);
    Frame(p,120,2); // >1% retries resets the streak
    Frame(p); Frame(p);
    Frame(p,120,0,true,false); // degraded timer is not a clean frame
    Frame(p); Frame(p);
    Frame(p,60,0,false); // incomplete frame resets the streak
    Frame(p); Frame(p);
    assert(p.BurstPackets()==4);
    Frame(p,120,1);
    assert(p.BurstPackets()==8); // one retry in 121 attempts is below 1%
    p.Reset();
    assert(p.BurstPackets()==4 && p.GapUs()==1000);
    std::cout<<"RTP pacer tests passed\n";
}
