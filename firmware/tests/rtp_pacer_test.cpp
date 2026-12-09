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
    // QVGA does not consume wait credit, even on a slow send.
    p.Reset(); p.BeginFrame(false);
    uint32_t credit=0;
    p.AccountApi(50000); p.AccountWait(10000); Burst(p);
    assert(p.BeforePacket(&credit)==1000 && credit==0);
    // VGA credits only actual elapsed time above the short-call threshold.
    p.Reset(); p.BeginFrame(true);
    p.AccountApi(400); p.AccountApi(800); p.AccountWait(200);
    Burst(p);
    assert(p.BeforePacket(&credit)==500 && credit==500);
    Burst(p);
    assert(p.BeforePacket(&credit)==1000 && credit==500);
    // Pressure still increases the adaptive gap. Retry time can cover it,
    // but excess credit must not carry into the next burst or frame.
    p.OnPressure(); p.AccountWait(50000); Burst(p);
    assert(p.BeforePacket(&credit)==0 && credit==1750);
    Burst(p);
    assert(p.BeforePacket(&credit)==1250 && credit==1750);
    p.AccountWait(50000); p.BeginFrame(true); Burst(p);
    assert(p.BeforePacket(&credit)==1250 && credit==1750);
    p.AccountWait(50000); p.BeginFrame(false); Burst(p);
    assert(p.BeforePacket(&credit)==1250 && credit==1750);
    p.Reset(); p.BeginFrame(true);
    // End of frame: no credit is consumed for a trailing burst gap.
    for(unsigned i=0;i<4;++i) { assert(p.BeforePacket()==0); p.OnSent(); p.AccountWait(2000); }
    p.BeginFrame(true); Burst(p);
    assert(p.BeforePacket(&credit)==1000 && credit==1750);
    // MJPEG adapts its burst size only at a boundary and starts with two.
    p.Reset(); p.BeginFrame(true, true);
    assert(p.BurstLimit()==2 && p.BeforePacket()==0);
    p.OnPressure(); p.AccountWait(1250); p.OnSent();
    assert(p.BeforePacket()==0); p.OnSent();
    assert(p.BeforePacket()==0 && p.BurstLimit()==1);
    p.OnSent();
    assert(p.BeforePacket()==1250);
    // Retain compressed-mode learning across frames, never across codecs.
    p.BeginFrame(true,true); assert(p.BurstLimit()==1);
    for(unsigned i=0;i<64;++i) {
        p.BeforePacket();
        p.OnSent();
    }
    p.BeginFrame(true,true); assert(p.BurstLimit()==4);
    p.BeginFrame(false,false); assert(p.BurstLimit()==4 && p.GapUs()==1000);
    std::cout<<"RTP pacer tests passed\n";
}
