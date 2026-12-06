#include <stackchan/config/perception_rate.h>
#include <stackchan/port_stage1/perception_mailbox.h>

using namespace stackchan::perception_rate;
static_assert(kDefaultFps == 10);
static_assert(!Valid(3) && Valid(4) && Valid(20) && !Valid(21));
static_assert(IntervalUs(4) == 250000);
static_assert(IntervalUs(10) == 100000);
static_assert(IntervalUs(20) == 50000);
static_assert(IntervalUs(15) == 66667);
static_assert(IntervalUs(0) == IntervalUs(kDefaultFps));
static_assert(Due(0, -1, 20));
static_assert(!Due(99999, 0, 10) && Due(100000, 0, 10));
// Changing the limit takes effect against the last actual capture time.
static_assert(!Due(100000, 0, 4) && Due(100000, 0, 20));
static_assert(kContextCount * IntervalUs(kMaxFps) >
              stackchan::stage1::kPerceptionMaxAgeMs * 1000LL);
int main() { return 0; }
