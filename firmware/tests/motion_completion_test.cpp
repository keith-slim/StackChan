#include "stackchan/controllers/motion/motion_completion.h"
#include <cassert>
#include <cstdio>
using namespace stackchan::stage1;
struct FakeServo {
    uint32_t revision = 1;
    bool available = true;
    bool moving = true;
    uint32_t getCommandRevision() const { return revision; }
    bool isMotionAvailable() const { return available; }
    bool isMoving() const { return moving; }
};
int main() {
    FakeServo servo;
    ServoCompletion c;
    c.Capture(servo, 1000);
    assert(!c.Poll(servo, 1000));
    assert(!c.Poll(servo, 1000 + ServoCompletion::kDeadlineMs - 1));
    assert(c.Poll(servo, 1000 + ServoCompletion::kDeadlineMs));
    assert(c.TimedOut() && c.Failed() && !c.Active());

    // Normal completion before the deadline is not a timeout.
    ServoCompletion done;
    done.Capture(servo, 0);
    servo.moving = false;
    assert(done.Poll(servo, 200));
    assert(!done.TimedOut() && !done.Failed());

    // Wrap-safe deadline.
    servo.moving = true;
    ServoCompletion wrap;
    const uint32_t start = 0xFFFFF000u;
    wrap.Capture(servo, start);
    assert(!wrap.Poll(servo, start + 1000));
    assert(wrap.Poll(servo, start + ServoCompletion::kDeadlineMs));
    assert(wrap.TimedOut());
    std::puts("PASS: motion completion deadline");
}
