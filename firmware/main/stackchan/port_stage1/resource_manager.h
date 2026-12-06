#pragma once
#include <cstdint>

namespace stackchan::stage1 {
// A single admission policy, fed with the existing state owners' snapshots.
// These predicates do not acquire hardware or change priorities. Physical
// servo command ownership remains with Motion/Servo's revision mechanism.
class ResourceManager {
public:
    struct Activity {
        bool standby = false;
        bool voice_reserved = false;
        bool linked_pending = false;
        bool conversation_pose = false;
        bool explicit_cue = false;
        bool wake_sequence = false;
        bool manual_sleep = false;
    };
    static bool EnvironmentAllowed(const Activity& a) {
        return a.standby && !a.voice_reserved && !a.conversation_pose &&
               !a.explicit_cue && !a.wake_sequence;
    }
    static bool IndependentVoiceAllowed(const Activity& a, bool clock_valid,
                                        bool activity, bool accepted_wake, bool awake_stable) {
        return clock_valid && a.standby && !activity && !accepted_wake &&
               !a.wake_sequence && !a.voice_reserved && !a.linked_pending &&
               !a.manual_sleep && awake_stable;
    }
    static bool NapBlocked(const Activity& a, bool activity, bool accepted_wake,
                           bool motion_interrupted, bool device_idle, bool motion_locked,
                           bool avatar_locked, bool due_motion) {
        return !a.standby || activity || accepted_wake || a.wake_sequence ||
               motion_interrupted || !device_idle || motion_locked || avatar_locked || due_motion;
    }
    static bool IdleMotionBlocked(bool low_battery, bool search_active, bool search_cancel,
                                  bool pitch_search, bool perception_pending, bool scene_owned,
                                  bool voice_blocks, uint32_t protect_until, uint32_t now) {
        return low_battery || search_active || search_cancel || pitch_search ||
               perception_pending || scene_owned || voice_blocks ||
               (protect_until != 0 && static_cast<int32_t>(now - protect_until) < 0);
    }
};
} // namespace stackchan::stage1
