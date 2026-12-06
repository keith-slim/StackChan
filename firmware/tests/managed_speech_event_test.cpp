#include "stackchan/events/speech/speech_event_base.h"
#include "stackchan/events/core/controller_events.h"
#include "stackchan/port_stage1/event_followup.h"
#include <cassert>

using namespace stackchan::stage1;
using namespace stackchan::events;

static int cancel_calls = 0;
static SpeechEventReceipt canceled_receipt;
static bool cancel_request(const SpeechEventReceipt& receipt) {
    ++cancel_calls;
    if (cancel_calls == 1) return false; // full queue: retry
    canceled_receipt = receipt;
    return true;
}
static void scene_dependency_cases() {
    LifecycleManager manager;
    NapEvent nap;
    WakeUpEvent wake;
    SleepTalkEvent talk;
    GreetingEvent greeting;
    DreamRemarkEvent dream;
    assert(manager.Register(nap) && manager.Register(wake) && manager.Register(talk) &&
           manager.Register(greeting) && manager.Register(dream));
    const auto start = [](const Context&) { return Result::Running; };
    auto submit = [](SpeechEventReceipt& receipt) {
        receipt = std::make_shared<std::atomic<SpeechEventResult>>(SpeechEventResult::Pending);
        return true;
    };
    Token nap_id,wake_id,talk_id,greeting_id,dream_id;
    SpeechEventReceipt receipt;
    assert(nap.Offer(manager,1,start,&nap_id));
    assert(talk.Offer(manager,2,submit,&receipt,nap_id,&talk_id,nullptr,Dependency::Concurrent));
    assert(manager.Complete(nap_id,3));
    assert(manager.Status(Id(EventType::Nap))==State::Stopping);
    assert(manager.Status(Id(EventType::SleepTalk))==State::Stopping);
    assert(!wake.Offer(manager,3,start,&wake_id,nullptr,nullptr,nap_id));
    assert(manager.Resources().Held(talk_id)==SpeechEventBase::kResources);
    receipt->store(SpeechEventResult::Canceled);
    manager.Service(4); manager.Service(5);
    assert(manager.LastResult(nap_id)==Result::Completed);
    assert(wake.Offer(manager,6,start,&wake_id,nullptr,nullptr,nap_id));
    assert(greeting.Offer(manager,7,submit,&receipt,wake_id,&greeting_id,nullptr,Dependency::Concurrent));
    receipt->store(SpeechEventResult::Completed);
    manager.Service(8);
    assert(manager.LastResult(greeting_id)==Result::Completed);
    assert(manager.Complete(wake_id,9));
    assert(dream.Offer(manager,2010,submit,&receipt,greeting_id,&dream_id));
    receipt->store(SpeechEventResult::Completed);
    manager.Service(2011);
    assert(manager.LastResult(dream_id)==Result::Completed);
    // An aborted scene cannot admit another wake event from its old token.
    assert(nap.Offer(manager,2020,start,&nap_id));
    assert(manager.Cancel(nap_id,2021));
    assert(!wake.Offer(manager,2022,start,&wake_id,nullptr,nullptr,nap_id));
}
int main() {
    scene_dependency_cases();
    LifecycleManager manager;
    GreetingEvent greeting;
    DreamRemarkEvent dream;
    SleepTalkEvent talk;
    SnoreEvent snore;
    assert(manager.Register(greeting) && manager.Register(dream) &&
           manager.Register(talk) && manager.Register(snore));
    SpeechEventReceipt greeting_receipt, actual, old, child_receipt;
    Token parent, child;
    int submissions=0;
    const auto submit = [&](SpeechEventReceipt& receipt) {
        ++submissions;
        receipt = std::make_shared<std::atomic<SpeechEventResult>>(SpeechEventResult::Pending);
        actual = receipt;
        return true;
    };
    assert(greeting.Offer(manager, 10, submit, &greeting_receipt, {}, &parent));
    assert(parent && greeting_receipt == actual && submissions==1);
    assert(manager.Resources().Held(parent)==SpeechEventBase::kResources);
    assert(!talk.Offer(manager, 11, submit) && submissions==1);
    voice::EventFollowup followup;
    followup.Select(10);
    assert(followup.Attach(greeting_receipt, parent));
    assert(!followup.Poll(11,true,true,true,false,true).ready);
    greeting_receipt->store(SpeechEventResult::Completed);
    manager.Service(12);
    assert(manager.LastResult(parent)==Result::Completed);
    assert(manager.Resources().Held(parent)==0);
    assert(!followup.Poll(12,true,false,false,true,true).ready);
    assert(!followup.Poll(13,true,false,false,true,true).ready);
    assert(!followup.Poll(14,true,false,false,true,false).ready);
    assert(!followup.Poll(2013,true,false,false,true,false).ready);
    assert(followup.Poll(2014,true,false,false,true,false).ready);
    assert(followup.ParentToken()==parent);
    assert(dream.Offer(manager,2014,submit,&child_receipt,followup.ParentToken(),&child,cancel_request));
    followup.Clear();
    assert(child && child_receipt==actual && submissions==2);
    assert(manager.Cancel(child,2015));
    assert(manager.Status(Id(EventType::DreamRemark))==State::Stopping);
    assert(manager.Resources().Held(child)==SpeechEventBase::kResources);
    assert(!snore.Offer(manager,2016,submit));
    assert(cancel_calls==1);
    manager.Service(2016);
    assert(cancel_calls==2 && canceled_receipt==child_receipt);
    manager.Service(2016);
    assert(cancel_calls==2);
    old=child_receipt;
    old->store(SpeechEventResult::Canceled);
    manager.Service(2017);
    assert(manager.LastResult(child)==Result::Canceled);
    assert(snore.Offer(manager,2018,submit));
    old->store(SpeechEventResult::Completed);
    manager.Service(2019);
    assert(manager.Status(Id(EventType::Snore))==State::Running);
    actual->store(SpeechEventResult::Failed);
    manager.Service(2020);
    assert(manager.Status(Id(EventType::Snore))==State::Idle);

    assert(greeting.Offer(manager,2021,submit,&greeting_receipt,{},&parent));
    greeting_receipt->store(SpeechEventResult::Failed);
    manager.Service(2022);
    assert(!dream.Offer(manager,2022,submit,nullptr,parent));
    assert(manager.ResourcesAvailable(SpeechEventBase::kResources));
    assert(!greeting.Offer(manager,2023,[](SpeechEventReceipt&) { return false; }));
    assert(manager.ResourcesAvailable(SpeechEventBase::kResources));
}
