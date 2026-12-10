#include "stackchan/controllers/speech/speech_controller.h"
#include "stackchan/events/core/controller_events.h"
#include <application.h>
#include <hal/hal.h>
#include <cassert>
using namespace stackchan::stage1;
using namespace stackchan::events;
namespace { bool quiet = false; }
namespace stackchan::stage1::quiet_mode { bool Active() { return quiet; } }

int main() {
    LifecycleManager manager;
    ControllerEvents events;
    voice::SpeechController controller;
    voice::Settings cfg;
    cfg.monologue_min=cfg.monologue_max=5;
    assert(events.Initialize(manager) && controller.BindLifecycle(manager));
    auto& app = Application::GetInstance();
    const auto start=[](const Context&) { return Result::Running; };
    Token nap,wake;
    assert(events.nap.Offer(manager,100,start,&nap));
    controller.EnterNap(cfg,100);
    assert(controller.RequestSleep(voice::Kind::SleepTalk,cfg,cfg.sleep_talk_prompt,101,nap));
    assert(app.Activity().type==Id(EventType::SleepTalk) && app.Activity().generation);
    assert(manager.Complete(nap,102) && app.cancel_requests==1);
    assert(manager.Status(Id(EventType::Nap))==stackchan::events::State::Stopping);
    assert(!manager.ResourcesAvailable(SpeechEventBase::kResources));
    SpeechEventResult outcome = SpeechEventResult::Completed;
    assert(controller.FinishSleep(cfg,102,&outcome)==voice::Kind::None && outcome==SpeechEventResult::Pending);
    app.Finish(SpeechEventResult::Canceled);
    assert(controller.FinishSleep(cfg,103,&outcome)==voice::Kind::SleepTalk && outcome==SpeechEventResult::Canceled);
    assert(controller.FinishSleep(cfg,103,&outcome)==voice::Kind::None && outcome==SpeechEventResult::Pending);
    manager.Service(103); manager.Service(104);
    assert(manager.LastResult(nap)==Result::Completed);
    controller.LeaveNap();
    assert(events.wake_up.Offer(manager,105,start,&wake,nullptr,nullptr,nap));
    controller.SceneChanged(Phase::NapWake,105);
    controller.SelectFollowup(105);
    controller.QueueScene(voice::Kind::Timer,wake);
    app.reject=true;
    controller.TickScene(cfg,Phase::NapWake,106);
    assert(!app.IsAnnouncementActive() && controller.CurrentActivity().scene_pending);
    app.reject=false;
    controller.TickScene(cfg,Phase::NapWake,107);
    assert(app.last_kind=="timer" && !controller.CurrentActivity().scene_pending);
    auto greeting=app.Activity();
    assert(greeting.type==Id(EventType::Greeting));
    app.Finish(SpeechEventResult::Completed);
    // Application has drained PCM, but the exact managed greeting is not yet terminal.
    assert(controller.CurrentActivity().AudioReserved());
    assert(controller.SceneSpeechResult()==Result::Running);
    manager.Service(108);
    assert(!controller.CurrentActivity().AudioReserved());
    assert(controller.SceneSpeechResult()==Result::Completed);
    assert(manager.Complete(wake,109));
    assert(!controller.TickFollowup(110,true,false,true));
    assert(!controller.TickFollowup(111,true,false,false));
    assert(!controller.TickFollowup(2110,true,false,false));
    assert(controller.TickFollowup(2111,true,false,false));
    GetHAL().now=2111;
    assert(controller.RequestFollowup(cfg,"dream"));
    assert(app.last_kind=="dream_remark" && !controller.FollowupActive());
    app.Finish(SpeechEventResult::Completed); manager.Service(2112);
    // A failed greeting must remain reserved until its terminal receipt is serviced.
    assert(events.wake_up.Offer(manager,2120,start,&wake));
    controller.SceneChanged(Phase::NapWake,2120);
    controller.QueueScene(voice::Kind::Timer,wake);
    controller.TickScene(cfg,Phase::NapWake,2121);
    app.Finish(SpeechEventResult::Failed);
    assert(controller.CurrentActivity().AudioReserved());
    manager.Service(2122);
    assert(!controller.CurrentActivity().AudioReserved());
    assert(controller.SceneSpeechResult()==Result::Failed);
    assert(manager.Complete(wake,2123,controller.SceneSpeechResult()));
    assert(manager.LastResult(wake)==Result::Failed);
    // A canceled scene must not allow a stale queued greeting to play.
    assert(events.wake_up.Offer(manager,2200,start,&wake));
    controller.SceneChanged(Phase::NapWake,2200);
    controller.QueueScene(voice::Kind::Timer,wake);
    assert(manager.Cancel(wake,2201));
    auto before=app.requests;
    controller.TickScene(cfg,Phase::NapWake,2202);
    assert(app.requests==before && !controller.CurrentActivity().scene_pending);
    // Quiet mode keeps the remaining random interval, not a new draw.
    assert(!controller.PollMonologue(cfg,Phase::Awake,true,3000));
    quiet=true;
    assert(!controller.PollMonologue(cfg,Phase::Awake,true,4000));
    assert(!controller.PollMonologue(cfg,Phase::Awake,true,500000));
    quiet=false;
    assert(!controller.PollMonologue(cfg,Phase::Awake,true,500000));
    assert(!controller.PollMonologue(cfg,Phase::Awake,true,798999));
    assert(controller.PollMonologue(cfg,Phase::Awake,true,799000));
    // Manual audio test is allowed even in quiet mode, with its own event ID.
    quiet=true; GetHAL().now=800000;
    assert(controller.Request(cfg,"test","test",true));
    assert(app.Activity().type==Id(EventType::VoiceTest));
    app.Finish(SpeechEventResult::Completed); manager.Service(800001);
    assert(manager.ResourcesAvailable(SpeechEventBase::kResources));
    quiet=false;
    controller.EnterNap(cfg,800002);
    assert(controller.RequestSleep(voice::Kind::SleepTalk,cfg,cfg.sleep_talk_prompt,800003));
    app.Finish(SpeechEventResult::Completed);
    assert(controller.FinishSleep(cfg,800004,&outcome)==voice::Kind::SleepTalk && outcome==SpeechEventResult::Completed);
    manager.Service(800004);
    // Drowsy speech is a child of the exact nap and may not continue
    // into the yawn even though both phases share the parent event.
    assert(events.nap.Offer(manager,800010,start,&nap));
    controller.SceneChanged(Phase::NapDrowsy,800010);
    assert(!controller.RequestDrowsyReply(cfg,800011,{}));
    quiet=true;
    assert(!controller.RequestDrowsyReply(cfg,800011,nap));
    quiet=false;
    assert(controller.RequestDrowsyReply(cfg,800012,nap));
    assert(app.Activity().type==Id(EventType::DrowsyReply));
    const auto canceled=app.cancel_requests;
    controller.SceneChanged(Phase::NapYawn,800013);
    assert(app.cancel_requests==canceled+1);
    assert(!manager.ResourcesAvailable(SpeechEventBase::kResources));
    app.Finish(SpeechEventResult::Canceled);
    manager.Service(800014);
    assert(manager.ResourcesAvailable(SpeechEventBase::kResources));
    assert(manager.Complete(nap,800015));
    assert(!controller.RequestDrowsyReply(cfg,800016,nap));
}
