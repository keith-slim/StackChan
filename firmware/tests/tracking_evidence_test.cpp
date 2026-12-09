#include <stackchan/port_stage1/tracking_evidence.h>
#include <cassert>
#include <initializer_list>
using namespace stackchan::stage1;
int main() {
    for (uint32_t interval : {50u, 250u, 500u, 1000u}) {
        EvidenceWindow evidence;
        for (uint32_t time=0;time<=4000;time+=interval) {
            evidence.Observe(time,1200);
            assert(evidence.Reached(kPersonLossMs)==(time>=kPersonLossMs));
            assert(evidence.Reached(kFaceResetMs)==(time>=kFaceResetMs));
        }
    }
    EvidenceWindow e;
    e.Observe(100,750);
    e.Observe(100,750);
    assert(!e.Reached(0));
    e.Observe(850,750);
    assert(e.Reached(750));
    e.Observe(1601,750); // missing transport evidence, not person loss
    assert(!e.Reached(750));
    e.Observe(1500,750); // out-of-order timestamps do not advance evidence
    assert(!e.Reached(750));
    e.Reset();
    e.Observe(0xffffff00u,750);
    e.Observe(244u,750); // millis() wrap: 500ms span
    assert(e.Reached(kFaceCenterHoldMs));
    assert(!e.Reached(kPersonLossMs));
    e.Reset();
    assert(!e.Reached(0));
}
