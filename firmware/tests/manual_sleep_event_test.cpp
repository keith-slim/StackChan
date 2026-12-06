#include "stackchan/events/sleep/manual_sleep_event.h"
#include <cassert>
using namespace stackchan::stage1;
using namespace stackchan::events;

static void clock_schedule_cases() {
    Config config;
    config.theatre = true;
    config.theatre_min_seconds = config.theatre_max_seconds = 10;
    config.naps = true;
    config.nap_chance = 100;
    config.nap_idle_min_minutes = config.nap_idle_max_minutes = 1;
    Clock clock;
    assert(clock.SetConfig(config));
    auto step = [&](uint32_t now, bool standby = true, bool voice_busy = false, bool blocked = false) {
        return clock.Step({now,720,true,standby,false,0,voice_busy,false,true,blocked});
    };
    assert(step(100).phase == Phase::Awake);
    assert(step(101).phase == Phase::Awake);
    assert(clock.TakeNapNotice().scheduled_ms == 60000);
    assert(step(10100).phase == Phase::Awake);
    assert(step(10101).phase == Phase::Theatre);
    assert(step(14101).phase == Phase::Awake);
    assert(step(60101,false).phase == Phase::Awake);
    assert(clock.NapDue(60101));
    assert(clock.TakeNapNotice().deferred);
    clock.ResetScene(); // conversation resets the scene, not the deferred draw
    assert(step(60102).phase == Phase::Awake);
    assert(clock.NapDue(60102));
    assert(step(60103,true,true).phase == Phase::Awake);
    assert(clock.NapDue(60103));
    assert(step(60104,true,false,true).phase == Phase::Awake);
    assert(clock.NapDue(60104));
    const auto accepted = step(60105);
    assert(accepted.phase == Phase::NapDrowsy && accepted.nap_draw == NapDraw::Won);
    assert(!clock.NapDue(60105));
}
int main() {
    clock_schedule_cases();
    ManualSleepEvent::Manager manager;
    ManualSleepEvent manual(manager);
    Clock clock;
    assert(manual.Initialize() && manual.Initialize());
    assert(!manual.Pending());
    manual.Publish(100);
    assert(manual.Pending());
    assert(!manual.Service(100));
    assert(!manual.TryStart(clock,100,12*60,true,false));
    assert(manual.Pending() && clock.CurrentPhase()==Phase::Boot);
    assert(!manual.Service(60100));
    assert(manual.Pending());
    assert(manual.Service(60101) && !manual.Pending());

    manual.Publish(70000);
    manual.Service(70000);
    assert(!manual.TryStart(clock,70000,1440,true,true));
    assert(manual.Pending());
    assert(manual.TryStart(clock,70001,12*60,true,true));
    assert(!manual.Pending() && clock.CurrentPhase()==Phase::NapDrowsy);

    clock.Reset();
    manual.Publish(80000);
    manual.Service(80000);
    manual.Publish(90000);
    manual.Service(90000);
    assert(!manual.Service(140001) && manual.Pending());
    manual.Reset(140002);
    assert(!manual.Pending());

    manual.Publish(UINT32_MAX-100);
    assert(!manual.Service(UINT32_MAX-100));
    assert(!manual.Service(59899) && manual.Pending());
    assert(manual.Service(59900) && !manual.Pending());

    Config invalid;
    invalid.nap_chance=31;
    assert(!ValidConfig(invalid) && !clock.SetConfig(invalid));
    Config config;
    config.naps=false;
    assert(ValidConfig(config) && clock.SetConfig(config));
    manual.Publish(1000);
    manual.Service(1000);
    assert(manual.TryStart(clock,1000,12*60,true,true));
    assert(clock.CurrentPhase()==Phase::NapDrowsy); // manual request independent of automatic nap enable
}
