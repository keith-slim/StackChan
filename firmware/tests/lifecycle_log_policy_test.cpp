#include "stackchan/port_stage1/lifecycle_log_policy.h"
#include <cassert>

using namespace stackchan::stage1::event_log;

int main() {
    const auto sd = [](const char* message) {
        return IsSdOnly(Group::Events, Category::Lifecycle, message);
    };
    assert(sd("[EVENT] phase=start event_id=264 parent_id=0 type=24 result=running elapsed_ms=0 acquired=0x018 held=0x018"));
    assert(sd("[EVENT] phase=stopping event_id=264 parent_id=0 type=24 result=completed elapsed_ms=0 acquired=0x018 held=0x018"));
    assert(sd("[EVENT] phase=end event_id=264 parent_id=0 type=24 result=completed elapsed_ms=0 acquired=0x018 held=0x000"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=24 result=failed elapsed_ms=0"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=24 result=timeout elapsed_ms=0"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=24 result=canceled elapsed_ms=0"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=24 result=skipped elapsed_ms=0"));
    assert(!sd("[EVENT] phase=unknown event_id=264 parent_id=0 type=24 result=completed"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=24"));
    assert(!sd("[EVENT] phase=end event_id=264 parent_id=0 type=4 result=completed"));
    for (unsigned type=1; type<=stackchan::events::Id(stackchan::events::EventType::LowBattery); ++type) {
        if (type == stackchan::events::Id(stackchan::events::EventType::IdleExpression)) continue;
        char message[128];
        std::snprintf(message, sizeof(message), "[EVENT] phase=end event_id=1 parent_id=0 type=%u result=completed", type);
        assert(!sd(message));
    }
    assert(!IsSdOnly(Group::Servo, Category::Lifecycle, "[EVENT] phase=end event_id=1 parent_id=0 type=24 result=completed"));
    assert(!IsSdOnly(Group::Events, Category::Speech, "[EVENT] phase=end event_id=1 parent_id=0 type=24 result=completed"));
    assert(IsSdOnly(Group::Events, Category::Memory, "[WS_MEM_DIAG] example"));
}
