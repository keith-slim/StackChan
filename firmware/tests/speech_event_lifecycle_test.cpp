#include <cassert>
#include <cstring>
#include <initializer_list>
#include <speech_event_lifecycle.h>
#include "stackchan/port_stage1/event_followup.h"

enum class Kind { None, Timer, Dream, Snore };
using namespace stackchan::stage1::voice;
using Result = SpeechEventResult;
using Phase = SpeechEventPhase;

int main() {
    SpeechEventSlot<Kind> slot;
    SpeechEventReceipt timer;
    AudioActivityToken activity{5,42,true};
    auto id = slot.Begin(Kind::Timer, 100, &timer,activity);
    assert(slot.Current().activity.generation == 42 && slot.Current().activity.external);
    assert(slot.IdForReceipt(timer) == id && slot.IdForReceipt({}) == 0);
    auto old_receipt = timer;
    assert(id && slot.CurrentKind() == Kind::Timer && SpeechResult(timer) == Result::Pending);
    assert(!slot.Begin(Kind::Dream, 200));
    assert(!slot.End(id, Result::Completed)); // Accepted is not played.
    assert(!slot.Advance(id, Phase::Draining));
    assert(slot.Advance(id, Phase::Connecting));
    assert(slot.BindTransport(id, 7));
    assert(slot.Current().transport_generation == 7);
    EventFollowup followup;
    followup.Select(0);
    assert(followup.Attach(timer));
    assert(!followup.Poll(1000, true, false, true, false, true).ready);
    assert(slot.End(id, Result::Failed));
    auto result = followup.Poll(1100, true, true, false, true, true);
    assert(result.ended && std::strcmp(result.ended, "parent_failed") == 0 && !followup.Active());
    assert(!slot.End(id, Result::Completed));
    assert(!slot.Current().activity);

    auto next = slot.Begin(Kind::Timer, 2000, &timer);
    assert(next && next != id && !slot.Matches(id));
    assert(slot.IdForReceipt(old_receipt) == 0 && slot.IdForReceipt(timer) == next);
    assert(!slot.Advance(id, Phase::Playing));
    assert(!slot.End(id, Result::Canceled));
    followup.Select(2000);
    assert(followup.Attach(timer));
    assert(slot.Advance(next, Phase::Playing));
    assert(slot.Advance(next, Phase::Draining));
    assert(slot.End(next, Result::Completed));
    // The previous busy sample may be stale when the receipt turns terminal.
    assert(!followup.Poll(3000, true, false, true, false, true).ended);
    assert(!followup.Poll(4000, true, false, false, true, false).ready);
    assert(!followup.Poll(5999, true, false, false, true, false).ready);
    assert(followup.Poll(6000, true, false, false, true, false).ready);
    assert(followup.Clear() && !followup.Active());

    // A stuck caption is bounded independently of repeated UI updates.
    next = slot.Begin(Kind::Timer, 10000, &timer);
    followup.Select(10000);
    followup.Attach(timer);
    slot.Advance(next, Phase::Playing);
    slot.End(next, Result::Completed);
    assert(!followup.Poll(11000, true, false, false, true, true).ready);
    assert(!followup.Poll(40999, true, false, false, true, true).ended);
    assert(followup.Poll(41000, true, false, false, true, true).ended);
    assert(!followup.Active());

    // Parent never accepted, canceled, timed out, skipped or interrupted.
    followup.Select(50000);
    assert(followup.Poll(65000, true, true, false, true, false).ended);
    for (auto outcome : {Result::Canceled, Result::TimedOut, Result::Skipped}) {
        next = slot.Begin(Kind::Timer, 70000, &timer);
        followup.Select(70000);
        followup.Attach(timer);
        slot.End(next, outcome);
        assert(followup.Poll(71000, true, false, false, true, false).ended);
    }
    next = slot.Begin(Kind::Timer, 80000, &timer);
    followup.Select(80000);
    followup.Attach(timer);
    slot.Advance(next, Phase::Playing);
    slot.End(next, Result::Completed);
    followup.Poll(81000, true, false, false, true, false);
    assert(followup.Poll(81001, true, false, true, false, false).ended);

    // A blocked request cannot renew its deadline.
    next = slot.Begin(Kind::Timer, 90000, &timer);
    followup.Select(90000);
    followup.Attach(timer);
    slot.Advance(next, Phase::Playing);
    slot.End(next, Result::Completed);
    followup.Poll(91000, true, false, false, true, false);
    followup.Poll(91001, true, false, false, true, false);
    assert(followup.Poll(93001, true, false, false, true, false).ready);
    assert(!followup.Poll(94000, true, false, false, true, true).ready);
    assert(followup.Poll(108001, true, false, false, true, true).ended);

    // A pending parent also has a hard bound, even if its producer stalls.
    next = slot.Begin(Kind::Timer, 110000, &timer);
    followup.Select(110000);
    followup.Attach(timer);
    assert(!followup.Poll(199999, true, false, true, false, false).ended);
    assert(followup.Poll(200000, true, false, true, false, false).ended);
    slot.End(next, Result::TimedOut);

    // Monotonic wrap and independent activity policy.
    followup.Select(UINT32_MAX - 5000);
    assert(!followup.Poll(4999, true, true, false, true, false).ended);
    assert(followup.Poll(9999, true, true, false, true, false).ended);
    Activity a{false, false, true};
    assert(!a.AudioReserved() && a.BlocksIndependent());
    assert(!(Activity{}).BlocksIndependent());
    return 0;
}
