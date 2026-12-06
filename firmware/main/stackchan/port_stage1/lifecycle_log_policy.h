#pragma once
#include "event_log.h"
#include "../events/core/event_base.h"
#include <cstdio>
#include <cstring>

namespace stackchan::stage1::event_log {
// Routine idle expressions belong in the SD diagnostics stream, not the
// limited Web event ring. Keep failures and every other event visible.
inline bool IsSdOnly(Group group, Category category, const char* message) {
    if (category == Category::Memory) return true;
    if (group != Group::Events || category != Category::Lifecycle || !message) return false;
    char phase[16]{}, result[16]{};
    unsigned type = 0;
    if (std::sscanf(message, "[EVENT] phase=%15s event_id=%*u parent_id=%*u type=%u result=%15s",
                    phase, &type, result) != 3 ||
        type != events::Id(events::EventType::IdleExpression)) return false;
    return (std::strcmp(phase, "start") == 0 && std::strcmp(result, "running") == 0) ||
           ((std::strcmp(phase, "stopping") == 0 || std::strcmp(phase, "end") == 0) &&
            std::strcmp(result, "completed") == 0);
}
} // namespace stackchan::stage1::event_log
