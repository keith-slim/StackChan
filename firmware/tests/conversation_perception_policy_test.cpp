#include "stackchan/port_stage1/conversation_perception_policy.h"
#include <cassert>
#include <initializer_list>

using namespace stackchan::stage1;
int main() {
    // The Idle between a sleep wake greeting and the listening handoff
    // must not stop the perception worker the wake word started.
    assert(!StopPerceptionOnConversationEnd(true));
    assert(StopPerceptionOnConversationEnd(false));
    for (int i=kDeviceStateUnknown; i<=kDeviceStateFatalError; ++i) {
        const auto state = static_cast<DeviceState>(i);
        assert(ConversationPerceptionAllowed(state, false) ==
            (state == kDeviceStateConnecting || state == kDeviceStateListening ||
             state == kDeviceStateSpeaking || state == kDeviceStateNotifying));
        assert(!ConversationPerceptionAllowed(state, true));
        assert(WakeFaceMayShow(state, false) ==
            (state == kDeviceStateListening || state == kDeviceStateSpeaking));
        assert(!WakeFaceMayShow(state, true));
        // The neck gesture is suppressed in every conversation state, even
        // when the face is centered and no servo correction is pending.
        assert(SpeechNeckYieldsToTracking(state, false) ==
            (state == kDeviceStateConnecting || state == kDeviceStateListening ||
             state == kDeviceStateSpeaking || state == kDeviceStateNotifying));
        assert(!SpeechNeckYieldsToTracking(state, true));
        for (bool standalone : {false, true}) {
            for (bool low_battery : {false, true}) {
                for (bool neck_busy : {false, true}) {
                    const bool active = ConversationPerceptionAllowed(state, standalone);
                    const auto expected = !active || low_battery ? ConversationPerceptionMode::Blocked :
                        neck_busy ? ConversationPerceptionMode::ObserveOnly : ConversationPerceptionMode::Track;
                    assert(ResolveConversationPerception(state, standalone, low_battery, neck_busy) == expected);
                }
            }
        }
    }
}
