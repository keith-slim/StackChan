#include <hal/board/rtp_pacer.h>
#include <cassert>
#include <iostream>

using stackchan::perception::RtpPacer;
static void Burst(RtpPacer& p) {
    for(unsigned i=0;i<RtpPacer::kBurstPackets;++i) {
        assert(p.BeforePacket()==0);
        p.OnSent();
    }
}
int main() {
    RtpPacer p;
    assert(p.GapUs()==1000);
    p.BeginFrame();
    Burst(p);
    assert(p.BeforePacket()==1000);
    assert(p.BeforePacket()==0);
    p.OnPressure();
    assert(p.GapUs()==1250);
    for(int i=0;i<100;++i) p.OnPressure();
    assert(p.GapUs()==1250); // repeated retries in one burst
    Burst(p);
    assert(p.BeforePacket()==1250);
    for(int i=0;i<10;++i) {
        p.OnPressure();
        Burst(p);
        assert(p.BeforePacket()==p.GapUs());
    }
    assert(p.GapUs()==2000);
    for(unsigned i=0;i<7;++i) {
        Burst(p);
        assert(p.BeforePacket()==2000);
    }
    Burst(p);
    assert(p.BeforePacket()==1750);
    for(unsigned i=0;i<48;++i) {
        Burst(p);
        assert(p.BeforePacket()==p.GapUs());
    }
    assert(p.GapUs()==500);
    p.OnPressure();
    assert(p.GapUs()==750);
    p.BeginFrame();
    assert(p.BeforePacket()==0 && p.GapUs()==750);
    p.OnSent();
    p.BeginFrame(); // no trailing gap on a partial frame
    assert(p.BeforePacket()==0 && p.GapUs()==750);
    p.Reset();
    assert(p.GapUs()==1000 && p.BeforePacket()==0);
    // A 120-packet frame has 29 gaps, not 30.
    unsigned waits=0;
    for(unsigned i=0;i<120;++i) {
        if(p.BeforePacket()) ++waits;
        p.OnSent();
    }
    assert(waits==29);
    p.BeginFrame();
    assert(p.BeforePacket()==0);
    std::cout<<"RTP pacer tests passed\n";
}
