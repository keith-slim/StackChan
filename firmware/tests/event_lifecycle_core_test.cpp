#include "stackchan/events/core/event_manager.h"
#include <cassert>
using namespace stackchan::events;
struct TestEvent : EventBase {
    Descriptor descriptor;
    bool ready = true, stopped = true;
    Result start = Result::Running, update = Result::Running;
    int starts = 0, updates = 0, stops = 0;
    explicit TestEvent(Descriptor d) : descriptor(d) {}
    Descriptor Describe() const override { return descriptor; }
    bool CanStart(const Context&) const override { return ready; }
    Result OnStart(const Context&) override { ++starts; return start; }
    Result OnUpdate(const Context&) override { ++updates; return update; }
    bool OnStop(const Context&, Result) override { ++stops; return stopped; }
};
static void legacy_core_cases() {
    EventManager<4> m;
    TestEvent a({1,1,1,100,200,true,false}), b({2,2,1,100,200,false,true}),
              c({3,1,2,100,200,false,false}), d({4,1,4,100,200,false,false}),
              extra({5,1,0,0,0,false,false});
    assert(m.Register(a) && m.Register(b) && m.Register(c) && m.Register(d));
    assert(!m.Register(a) && !m.Register(extra));
    auto at = m.Request(1,0); assert(at && !m.Request(1,0));
    auto ct = m.Request(3,0,at); assert(ct);
    m.Tick(0); assert(a.starts == 1 && c.starts == 0 && m.Resources().Held(at)==1);
    a.stopped = false;
    auto bt = m.Request(2,1); assert(bt);
    auto dt = m.Request(4,1); assert(dt);
    m.Tick(1);
    assert(m.Status(1)==State::Stopping && m.Status(2)==State::Pending && d.starts==1);
    assert(m.Resources().Held(at)==1 && m.Resources().Held(bt)==0);
    assert(!m.Unregister(1,2));
    a.stopped = true;
    m.Tick(3);
    assert(m.Status(1)==State::Idle && m.Status(2)==State::Running && m.LastResult(ct)==Result::Skipped);
    assert(m.Resources().Held(at)==0 && m.Resources().Held(bt)==1);
    assert(m.Unregister(1,3) && m.Register(a));
    auto an = m.Request(1,4); assert(an && an!=at && !m.Cancel(at,4));
    b.update = Result::Completed;
    auto cn = m.Request(3,4,bt); assert(cn);
    m.Tick(5);
    assert(a.starts==2 && c.starts==1 && m.LastResult(bt)==Result::Completed);
    a.update=Result::Failed;
    m.Tick(6); assert(m.LastResult(an)==Result::Failed && m.Resources().Held(an)==0);
    auto again=m.Request(1,UINT32_MAX-49); a.ready=false;
    m.Service(49); assert(m.Status(1)==State::Pending);
    m.Service(50); assert(m.LastResult(again)==Result::TimedOut);
    assert(m.Cancel(cn,51) && m.LastResult(cn)==Result::Canceled);
    assert(m.Cancel(dt,51) && m.LastResult(dt)==Result::Canceled);
    ResourceManager resources;
    assert(resources.Acquire({1,1},3));
    assert(!resources.Acquire({2,2},6));
    assert(resources.Held({2,2})==0);
    resources.Release({1,2}); assert(resources.Held({1,1})==3);
    resources.Release({1,1}); assert(resources.Acquire({2,2},6));
}

static void concurrent_child_cases() {
    EventManager<4> m;
    TestEvent parent({1,3,Mask(Resource::LiveSession),100,200}),
              child({2,2,Mask(Resource::ServoYaw),100,200}),
              successor({3,1,Mask(Resource::AudioOutput),100,200}),
              contender({4,1,Mask(Resource::ServoYaw),100,200});
    assert(m.Register(parent) && m.Register(child) && m.Register(successor) && m.Register(contender));
    const auto p=m.Request(1,0);
    const auto c=m.Request(2,0,p,Dependency::Concurrent);
    const auto s=m.Request(3,0,p);
    assert(p && c && s);
    m.Tick(0);
    assert(parent.starts==1 && child.starts==1 && successor.starts==0);
    child.stopped=false;
    parent.update=Result::Completed;
    const auto x=m.Request(4,1);
    m.Tick(1);
    assert(m.Status(1)==State::Stopping && m.Status(2)==State::Stopping);
    assert(m.Resources().Held(p)==Mask(Resource::LiveSession));
    assert(m.Resources().Held(c)==Mask(Resource::ServoYaw));
    assert(m.Status(4)==State::Pending && successor.starts==0);
    child.stopped=true;
    m.Tick(2); m.Tick(3);
    assert(m.LastResult(p)==Result::Completed && m.LastResult(c)==Result::Canceled);
    assert(m.Status(3)==State::Running && m.Status(4)==State::Running);
    assert(m.SetEnabled(4,false,4) && m.LastResult(x)==Result::Canceled);
    assert(!m.Request(4,5));
    assert(m.SetEnabled(4,true,5) && m.Request(4,5));
    assert(!m.Request(2,5,p,Dependency::Concurrent));
    assert(!m.Cancel(c,5));
}
static void lease_and_preemption_cases() {
    ResourceManager resources;
    {
        ResourceLease first;
        assert(first.Acquire(resources, {1,1}, 3));
        ResourceLease second(static_cast<ResourceLease&&>(first));
        first.Reset();
        assert(resources.Held({1,1}) == 3);
        assert(!second.Acquire(resources, {2,1}, 4));
    }
    assert(resources.Held({1,1}) == 0);
    EventManager<4> manager;
    TestEvent a({1,1,1,100,100,true,false}), b({2,1,2,100,100,false,false}),
              c({3,2,3,100,100,false,true}), child({4,3,1,100,100,false,true});
    assert(manager.Register(a) && manager.Register(b) && manager.Register(c) && manager.Register(child));
    const auto at = manager.Request(1,0); auto bt = manager.Request(2,0);
    manager.Tick(0);
    auto ct = manager.Request(3,1);
    manager.Tick(1);
    assert(manager.Status(1)==State::Running && manager.Status(2)==State::Running);
    assert(manager.Status(3)==State::Pending && a.stops==0);
    assert(manager.Cancel(ct,2));
    const auto dt=manager.Request(4,2,at,Dependency::Concurrent);
    manager.Tick(2);
    assert(manager.Status(1)==State::Running && manager.Status(4)==State::Pending);
    assert(a.stops==0 && child.starts==0);
    assert(manager.Cancel(dt,3));
    assert(manager.Cancel(bt,3));
    ct=manager.Request(3,3);
    manager.Tick(3);
    assert(manager.LastResult(at)==Result::Canceled && manager.Status(3)==State::Running);
    assert(manager.Resources().Held(ct)==3);
}
static void scheduler_cases() {
    EventScheduler::Deadline d;
    assert(!d.Armed());
    d.Arm(UINT32_MAX-10, 20);
    assert(d.Armed() && !d.Due(8) && d.Due(9));
    d.Clear();
    assert(!d.Due(10));
    EventScheduler::PausableInterval p;
    int draws=0;
    const auto delay=[&] { ++draws; return 300U; };
    p.Arm(100,200);
    p.Pause(150,delay); p.Pause(300,delay);
    assert(p.Paused() && draws==0);
    p.Resume(1000);
    assert(!p.Paused() && !p.Due(1149) && p.Due(1150));
    p.Clear(); p.Pause(1200,delay); p.Resume(2000);
    assert(draws==1 && !p.Due(2299) && p.Due(2300));
    p.Pause(2400,delay); p.Resume(3000);
    assert(!p.Due(3000) && p.Due(3001));
}
static void optional_resource_cases() {
    EventManager<3> m;
    constexpr auto yaw = Mask(Resource::ServoYaw), pitch = Mask(Resource::ServoPitch);
    TestEvent a({1,1,yaw,100,100}), b({2,1,pitch,100,100}), invalid({3,1,1U<<31,100,100});
    assert(m.Register(a) && m.Register(b) && !m.Register(invalid));
    assert(!m.ResourcesAvailable(1U<<31));
    auto at=m.Request(1,0), bt=m.Request(2,0);
    m.Tick(0);
    assert(!m.AcquireOptional(at,pitch));
    assert(m.Complete(bt,1));
    assert(m.AcquireOptional(at,pitch));
    assert(m.Resources().Held(at)==(yaw|pitch));
    assert(!m.ReleaseOptional(at,yaw));
    assert(m.ReleaseOptional(at,pitch));
    assert(m.ResourcesAvailable(pitch));
    a.stopped=false;
    assert(m.Complete(at,2));
    assert(!m.ReleaseOptional(at,pitch) && !m.AcquireOptional(at,pitch));
    assert(m.Resources().Held(at)==yaw);
    a.stopped=true; m.Service(3);
    assert(m.LastResult(at)==Result::Completed && m.ResourcesAvailable(yaw));
    auto next=m.Request(1,4); m.Tick(4);
    assert(next!=at && !m.Complete(at,5) && !m.ReleaseOptional(at,pitch));
    assert(m.Resources().Held(next)==yaw);
}
static LifecycleRecord records[16];
static unsigned record_count;
static void record_lifecycle(const LifecycleRecord& entry) { records[record_count++] = entry; }
static void lifecycle_log_cases() {
    record_count=0;
    EventManager<2> manager(nullptr, record_lifecycle);
    TestEvent parent({1,2,1,100,100}), child({2,1,2,100,100});
    assert(manager.Register(parent) && manager.Register(child));
    auto p=manager.Request(1,100); manager.Tick(102);
    assert(records[record_count-1].acquired==1 && records[record_count-1].held==1);
    assert(manager.AcquireOptional(p,4));
    assert(manager.ReleaseOptional(p,4));
    assert(manager.Complete(p,104));
    assert(records[record_count-1].acquired==5 && records[record_count-1].held==0);
    auto c=manager.Request(2,105,p); assert(c); manager.Tick(106);
    child.stopped=false;
    assert(manager.Complete(c,108));
    assert(records[record_count-1].state==State::Stopping);
    child.stopped=true; manager.Service(110);
    const auto& final=records[record_count-1];
    assert(final.token==c && final.parent==p && final.state==State::Idle);
    assert(final.requested_at==105 && final.started_at==106 && final.now==110 && final.started);
    assert(final.acquired==2 && final.held==0);
}
static void cleanup_only_cases() {
    EventManager<3> manager;
    TestEvent stopping({1,1,1,100,100}), running({2,1,2,100,100}), pending({3,1,4,100,100});
    assert(manager.Register(stopping) && manager.Register(running) && manager.Register(pending));
    const auto a=manager.Request(1,0), b=manager.Request(2,0);
    manager.Tick(0);
    stopping.stopped=false;
    assert(manager.Cancel(a,1));
    assert(manager.Request(3,1));
    manager.ServiceCleanup(2);
    assert(manager.Status(1)==State::Stopping && manager.Resources().Held(a)==1);
    assert(running.updates==0 && pending.starts==0);
    stopping.stopped=true;
    manager.ServiceCleanup(3);
    assert(manager.LastResult(a)==Result::Canceled && manager.ResourcesAvailable(1));
    assert(manager.Status(2)==State::Running && manager.Resources().Held(b)==2);
    assert(manager.Status(3)==State::Pending && running.updates==0 && pending.starts==0);
}
int main() { cleanup_only_cases(); lifecycle_log_cases(); legacy_core_cases(); concurrent_child_cases(); lease_and_preemption_cases(); scheduler_cases(); optional_resource_cases(); }
