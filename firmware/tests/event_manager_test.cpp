#include "stackchan/port_stage1/resource_manager.h"
#include <cassert>
using namespace stackchan::stage1;
// The legacy three-event tuple registry has been retired. Exercise the actual
// admission policy here; registry and ownership tests use the common manager
// in event_lifecycle_core_test.cpp and controller_events_test.cpp.
int main() {
    ActivityPolicy::Activity a{};
    a.standby = true;
    assert(ActivityPolicy::EnvironmentAllowed(a));
    assert(ActivityPolicy::IndependentVoiceAllowed(a,true,false,false,true));
    assert(!ActivityPolicy::NapBlocked(a,false,false,false,true,false,false,false));
    a.linked_pending = true;
    assert(!ActivityPolicy::IndependentVoiceAllowed(a,true,false,false,true));
    assert(ActivityPolicy::EnvironmentAllowed(a));
    a.wake_sequence = true;
    assert(ActivityPolicy::NapBlocked(a,false,false,false,true,false,false,false));
    assert(!ActivityPolicy::EnvironmentAllowed(a));
    assert(ActivityPolicy::IdleMotionBlocked(false,false,false,false,false,false,false,100,90));
    assert(!ActivityPolicy::IdleMotionBlocked(false,false,false,false,false,false,false,100,100));
}
