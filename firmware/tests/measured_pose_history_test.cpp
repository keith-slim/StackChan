#include <stackchan/motion/measured_pose_history.h>
#include <cassert>
using namespace stackchan::motion;
int main() {
    MeasuredPoseHistory h;
    int angle=123;
    assert(!h.At(100,angle) && angle==123);
    h.Record(100,0); h.Record(110,10); h.Record(150,50); h.Record(200,100);
    assert(h.At(100,angle) && angle==0);
    assert(h.At(125,angle) && angle==25);
    assert(h.At(175,angle) && angle==75);
    assert(!h.At(201,angle) && !h.At(99,angle));
    h.Record(400,300);
    assert(!h.At(300,angle));
    h.Reset();
    h.Record(0xfffffff0u,-16); h.Record(64,64);
    assert(h.At(24,angle) && angle==24);
    h.Record(64,66);
    assert(h.At(64,angle) && angle==66);
    h.Reset();
    for (unsigned i=0;i<40;++i) h.Record(i*50,static_cast<int>(i));
    assert(!h.At(0,angle));
    assert(h.At(1000,angle) && angle==20);
    assert(h.At(1950,angle) && angle==39);
    h.Reset(); assert(!h.At(1950,angle));
    assert(RemainingCorrection(100,10,50)==60);
    assert(RemainingCorrection(100,10,150)==0);
    assert(RemainingCorrection(100,10,-50)==100);
    assert(RemainingCorrection(-100,10,-50)==-40);
    assert(RemainingCorrection(-100,10,-150)==0);
    assert(RemainingCorrection(-100,10,50)==-100);
    assert(RemainingCorrection(0,10,50)==0);
}
