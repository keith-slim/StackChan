#include "stackchan/port_stage1/lifecycle_log_policy.h"
#include <cassert>
#include <initializer_list>
using namespace stackchan::stage1::event_log;
using namespace stackchan::events;
int main() {
    for (auto type : {EventType::IdleMotion, EventType::IdleExpression}) {
        LifecycleRecord record{{Id(type),42},{},State::Running,Result::Running,10,1,2,true};
        assert(!ShouldRecordLifecycle(record));
        record.state=State::Stopping; record.result=Result::Failed;
        assert(!ShouldRecordLifecycle(record));
        record.state=State::Idle;
        assert(ShouldRecordLifecycle(record));
        record.result=Result::TimedOut;
        assert(ShouldRecordLifecycle(record));
        for(auto result : {Result::Completed,Result::Canceled,Result::Skipped}) {
            record.result=result; assert(!ShouldRecordLifecycle(record));
        }
    }
    LifecycleRecord tracking{{Id(EventType::FaceTracking),43},{},State::Running,Result::Running,10,1,2,true};
    assert(ShouldRecordLifecycle(tracking));
    tracking.state=State::Idle; tracking.result=Result::Completed;
    assert(ShouldRecordLifecycle(tracking));
    tracking.state=State::Pending; assert(!ShouldRecordLifecycle(tracking));
    tracking.state=State::Idle; tracking.result=Result::Canceled; tracking.started=false;
    assert(!ShouldRecordLifecycle(tracking));
    assert(IsSdOnly(Group::Events, Category::Memory, "[WS_MEM_DIAG] example"));
    assert(!IsSdOnly(Group::Servo, Category::Servo, "[SERVO_FAULT] example"));
}
