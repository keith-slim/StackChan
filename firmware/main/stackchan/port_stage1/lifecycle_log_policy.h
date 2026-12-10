#pragma once
#include "event_log.h"
#include "../events/core/event_base.h"

namespace stackchan::stage1::event_log {
// Normal idle expression and motion need no console, Web or SD record.
// A fault carries its own exact command receipt; retain terminal abnormal events.
inline bool ShouldRecordLifecycle(const events::LifecycleRecord& record) {
    using namespace events;
    if (record.state == State::Pending || (!record.started && record.result == Result::Canceled)) return false;
    const auto type = static_cast<EventType>(record.token.type);
    if (type == EventType::IdleMotion || type == EventType::IdleExpression)
        return record.state == State::Idle && (record.result == Result::Failed || record.result == Result::TimedOut);
    return true;
}
inline bool IsSdOnly(Group, Category category, const char*) {
    return category == Category::Memory;
}
} // namespace stackchan::stage1::event_log
