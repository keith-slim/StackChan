#include "stackchan/events/core/controller_events.h"
#include <cassert>
#include <atomic>
#include <thread>
#include <vector>
using namespace stackchan::events;
using namespace stackchan::stage1;
namespace {
std::vector<LifecycleRecord> records;
ControllerEventManager* racing_manager = nullptr;
Token racing_parent{};
void Record(const LifecycleRecord& r) {
    records.push_back(r);
    if (racing_manager && r.parent == racing_parent && r.state == State::Running) {
        auto* manager = racing_manager;
        racing_manager = nullptr;
        assert(manager->External().Finish(racing_parent, r.now, Result::Completed));
    }
}
constexpr auto output = Mask(Resource::AudioOutput), input = Mask(Resource::AudioInput),
    live = Mask(Resource::LiveSession), yaw = Mask(Resource::ServoYaw);
constexpr auto conversation = Id(EventType::Conversation), reply = Id(EventType::WakeReply), prep = Id(EventType::WakeReplyPreparation);
}
int main() {
    ControllerEventManager manager(nullptr, Record);
    ControllerEvents controllers;
    assert(controllers.Initialize(manager));
    auto& external = manager.External();
    assert(manager.RegisterExternal({conversation,100,0,0,0},true));
    assert(manager.RegisterExternal({reply,100,output,0,0}));
    assert(manager.RegisterExternal({prep,20,live,0,0}));
    auto parent = external.Begin(conversation, 10);
    assert(parent && external.Active(parent));
    auto wake = external.Begin(reply, 11,0,parent);
    assert(wake && manager.Resources().Held(wake)==output);
    assert(!external.CanAttach(wake));
    assert(!external.Begin(prep,12,0,wake));
    assert(!manager.Request(Id(EventType::FaceTracking),12,wake,Dependency::Concurrent));
    assert(!external.Acquire(parent,output|input|live));
    assert(!external.Begin(reply,12,0,parent));
    assert(external.Finish(wake,13,Result::Completed));
    assert(external.Acquire(parent,output|input|live));
    assert(!external.Begin(prep,14));
    assert(!external.Finish(wake,15,Result::Canceled));
    assert(manager.Resources().Held(parent)==(output|input|live));
    Token child;
    bool stop_ack=false;
    assert(controllers.person_search.Offer(manager,16,[](const Context&){return Result::Running;}, &child,&stop_ack,
        [](void* p,const Context&,Result){return *static_cast<bool*>(p);},parent,Dependency::Concurrent));
    assert(manager.AcquireOptional(child,yaw));
    assert(external.Finish(parent,17,Result::Completed));
    assert(!external.Active(parent));
    assert(!manager.IsRunning(child));
    assert(!manager.AcquireOptional(child, Mask(Resource::ServoPitch)));
    assert(!external.CanAttach(parent));
    assert(!manager.Request(Id(EventType::FaceTracking),18,parent,Dependency::Concurrent));
    assert(!external.Begin(reply,18,0,parent));
    assert(manager.ResourcesAvailable(output|input|live));
    manager.Service(19);
    assert(manager.Status(Id(EventType::PersonSearch))==State::Stopping);
    assert(!manager.ResourcesAvailable(yaw));
    assert(!external.Begin(conversation,20));
    stop_ack=true;
    manager.Service(21);
    assert(manager.ResourcesAvailable(yaw));
    assert(records.back().token==parent && records.back().state==State::Idle);
    assert(records.back().acquired==(output|input|live) && records.back().held==0);
    auto next = external.Begin(conversation,22,output|input|live);
    assert(next && next!=parent);
    assert(!external.Finish(parent,23,Result::Canceled));
    manager.ReleaseCompletedExternalResources(parent,output|input|live);
    assert(manager.Resources().Held(next)==(output|input|live));
    assert(external.Finish(next,24,Result::Completed));
    manager.Service(25);
    // The foreign parent may finish during the lifecycle observer, before
    // the child controller has been invoked. Do not run either start or stop.
    auto race = external.Begin(conversation,26);
    assert(race);
    racing_parent = race;
    racing_manager = &manager;
    unsigned starts=0, stops=0;
    Token not_started;
    assert(!controllers.person_search.Offer(manager,27,[&](const Context&) {
        ++starts; return Result::Running;
    }, &not_started, &stops, [](void* p,const Context&,Result){++*static_cast<unsigned*>(p);return true;},race,Dependency::Concurrent));
    assert(starts==0 && stops==0 && !not_started);
    assert(records.back().parent==race && records.back().state==State::Idle &&
           records.back().result==Result::Canceled && records.back().started);
    assert(!racing_manager && manager.ResourcesAvailable(yaw));
    manager.Service(28);
    assert(!external.Finish({},29,Result::Completed));
    // Real synchronous service operations use the same ledger as events.
    const auto camera = Mask(Resource::Camera), storage = Mask(Resource::Storage);
    {
        ResourceLease sd;
        assert(manager.AcquireService(sd, ServiceOwner::Storage, camera | storage));
        assert(!manager.ResourcesAvailable(camera | storage));
        ResourceLease photo;
        assert(!manager.AcquireService(photo, ServiceOwner::Camera, camera));
        assert(!manager.AcquireOptional(child,camera)); // stale event cannot acquire
    }
    assert(manager.ResourcesAvailable(camera | storage));
    {
        ResourceLease photo, sd;
        assert(manager.AcquireService(photo, ServiceOwner::Camera, camera));
        assert(!manager.AcquireService(sd, ServiceOwner::Storage, camera | storage));
        assert(manager.ResourcesAvailable(storage)); // failed acquire is atomic
        photo.Reset();
        assert(manager.AcquireService(sd, ServiceOwner::Storage, camera | storage));
    }
    assert(manager.ResourcesAvailable(camera | storage));
    // The ledger may be used from the real audio and UI owner tasks at once.
    // Concurrent admission to the same resource must never produce two owners.
    ResourceManager ledger;
    auto first=ledger.NewToken(1), second=ledger.NewToken(2);
    for (int i=0;i<100;++i) {
        std::atomic<unsigned> ready{0};
        bool a=false,b=false;
        auto compete=[&](Token t,bool& acquired){ready.fetch_add(1);while(ready.load()<2)std::this_thread::yield();acquired=ledger.Acquire(t,output|live);};
        std::thread thread(compete,first,std::ref(a));
        compete(second,b);thread.join();
        assert(a!=b);
        ledger.Release(first);ledger.Release(second);
    }
}
