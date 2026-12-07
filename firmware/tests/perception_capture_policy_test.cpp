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
    assert(Choose(start - 1, start).discard == 1);
    // A reused image ages from the prior capture, not this request.
    assert(stackchan::stage1::IsPerceptionFresh(1700, short_gap.image_started_us / 1000));
    assert(!stackchan::stage1::IsPerceptionFresh(1751, short_gap.image_started_us / 1000));
}
