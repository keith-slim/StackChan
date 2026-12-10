#include "stackchan/motion/servo_fault_log.h"
#include <cassert>
#include <vector>
using namespace stackchan::motion;
using namespace stackchan::events;
struct Record { ServoFaultSample sample; uint32_t first, count; };
int main() {
    ServoFaultLog log;
    std::vector<Record> out;
    auto emit=[&](const ServoFaultSample& sample, uint32_t first, uint32_t count) {
        out.push_back({sample,first,count});
    };
    const CommandIdentity idle{{Id(EventType::IdleMotion),42},7};
    const CommandIdentity track{{Id(EventType::FaceTracking),43},8};
    log.Record({idle,100,10,9,1,1},1,emit);
    log.Record({idle,120,11,9,21,1},1,emit);
    log.Record({track,140,12,11,1,1},1,emit);
    assert(out.size()==3);
    assert(out[0].sample.command==idle && out[0].count==1);
    assert(out[1].sample.command==idle && out[1].first==120 && out[1].count==1);
    assert(out[2].sample.command==track && out[2].count==1);
    log.Record({track,160,13,11,21,1},2,emit);
    log.FlushDue(10159,emit);
    assert(out.size()==3);
    log.FlushDue(10160,emit);
    assert(out.size()==4 && out.back().sample.command==track && out.back().count==2);
    const CommandIdentity next{{Id(EventType::FaceTracking),43},9};
    log.Record({next,10161,13,11,22,1},1,emit);
    assert(out.back().sample.command==next);
    log.Record({next,10162,13,11,23,2},1,emit);
    assert(out.back().sample.error==2);
    log.Record({{},10163,-1,-1,0,1},1,emit);
    assert(!out.back().sample.command.event);
    log.FlushDue(25000,emit);
    assert(out.size()==7);
}
