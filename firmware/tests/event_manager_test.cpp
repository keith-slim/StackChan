#include "stackchan/port_stage1/event_manager.h"
#include "stackchan/port_stage1/resource_manager.h"
#include <cassert>
using namespace stackchan::stage1;
struct Context { bool weather; bool remark; bool monologue; };
template<int Index> struct TestEvent {
    int ticks = 0, accepted = 0;
    bool Tick(const Context& c, bool available) {
        ++ticks;
        bool due = Index == 0 ? c.weather : Index == 1 ? c.remark : c.monologue;
        if (!available || !due) return false;
        ++accepted; return true;
    }
    void Reset() { ticks = accepted = 0; }
};
int main() {
    EventManager<Context, TestEvent<0>, TestEvent<1>, TestEvent<2>> manager;
    assert(manager.Tick({true,true,true}, true));
    assert(manager.Get<TestEvent<0>>().accepted == 1);
    assert(manager.Get<TestEvent<1>>().ticks == 1 && manager.Get<TestEvent<1>>().accepted == 0);
    assert(manager.Get<TestEvent<2>>().ticks == 1 && manager.Get<TestEvent<2>>().accepted == 0);
    assert(manager.Tick({false,true,true}, true));
    assert(manager.Get<TestEvent<1>>().accepted == 1);
    assert(!manager.Tick({true,true,true}, false));
    assert(manager.Get<TestEvent<2>>().ticks == 3);
    manager.Reset();
    assert(manager.Get<TestEvent<0>>().ticks == 0);
    EventManager<Context, TestEvent<2>> reduced;
    assert(reduced.Tick({true,true,true}, true));
    ResourceManager::Activity a{};
    a.standby = true;
    assert(ResourceManager::EnvironmentAllowed(a));
    assert(ResourceManager::IndependentVoiceAllowed(a,true,false,false,true));
    assert(!ResourceManager::NapBlocked(a,false,false,false,true,false,false,false));
    a.linked_pending = true;
    assert(!ResourceManager::IndependentVoiceAllowed(a,true,false,false,true));
    assert(ResourceManager::EnvironmentAllowed(a));
    a.wake_sequence = true;
    assert(ResourceManager::NapBlocked(a,false,false,false,true,false,false,false));
    assert(!ResourceManager::EnvironmentAllowed(a));
    assert(ResourceManager::IdleMotionBlocked(false,false,false,false,false,false,false,100,90));
    assert(!ResourceManager::IdleMotionBlocked(false,false,false,false,false,false,false,100,100));
}
