#include <hal/board/perception_capture_policy.h>
#include <cassert>
using namespace stackchan::perception_capture;
int main() {
    constexpr int64_t start = 1000000;
    assert(Choose(start, -1).discard == 1);
    assert(Choose(start, -1).image_started_us == start);
    const auto short_gap = Choose(start + 250000, start);
    assert(short_gap.discard == 0 && short_gap.image_started_us == start);
    assert(Choose(start + kReuseWindowUs, start).discard == 0);
    assert(Choose(start + kReuseWindowUs + 1, start).discard == 1);
    assert(Choose(start, start).discard == 1);
    // A recent queue alone cannot relax the conservative image age.
    assert(RecentQueue(start + 390000, start + 350000));
    assert(Choose(start + 390000, start).discard == 1);
    assert(Choose(start - 1, start).discard == 1);
    // A reused image ages from the prior capture, not this request.
    assert(stackchan::stage1::IsPerceptionFresh(1700, short_gap.image_started_us / 1000));
    assert(!stackchan::stage1::IsPerceptionFresh(1751, short_gap.image_started_us / 1000));
    // VGA MJPEG may reuse a queue bounded by half of its existing age limit.
    assert(Choose(start + 600000, start, 1200).discard == 0);
    assert(Choose(start + 600001, start, 1200).discard == 1);
    assert(Choose(start + 400000, start, 750).discard == 1);
    assert(RecentQueue(start+150000,start));
    assert(!RecentQueue(start+150001,start));
    assert(!RecentQueue(start,-1));
    assert(PoseTime(start, start + 100000) == start + 100000);
    assert(PoseTime(start, start + 150000) == start + 150000);
    assert(PoseTime(start, start + 150001) == -1);
    assert(PoseTime(-1, start) == -1);
    assert(PoseTime(start, start - 1) == -1);
    LoanRetry retry;
    assert(retry.Allow(start) && !retry.Waiting() && !retry.ProbeDue(start));
    assert(retry.Failed(start)==2000000);
    assert(!retry.Allow(start+1999999));
    assert(retry.ProbeDue(start+2000000));
    assert(retry.Failed(start+2000000)==4000000);
    assert(!retry.Allow(start+5999999));
    assert(retry.ProbeDue(start+6000000));
    assert(retry.Failed(start+6000000)==8000000);
    assert(retry.Failed(start+14000000)==16000000);
    assert(retry.Failed(start+30000000)==16000000);
    assert(retry.ProbeDue(start+46000000));
    assert(retry.Returned());
    assert(!retry.Waiting() && retry.Allow(start+46000000));
    assert(retry.Failed(start+46000000)==2000000);
    retry.Block();
    assert(!retry.Allow(start+100000000) && !retry.ProbeDue(start+100000000));
    assert(!retry.Returned() && retry.Failed(start+100000000)==0);
    retry={};
    assert(retry.Allow(start) && !retry.Returned());
}
