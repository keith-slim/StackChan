#include "stackchan/port_stage1/conversation_perception_policy.h"
#include <cassert>
#include <initializer_list>

using namespace stackchan::stage1;
int main() {
    for (int i=kDeviceStateUnknown; i<=kDeviceStateFatalError; ++i) {
        const auto state = static_cast<DeviceState>(i);
        assert(ConversationPerceptionAllowed(state, false) ==
            (state == kDeviceStateConnecting || state == kDeviceStateListening ||
             state == kDeviceStateSpeaking || state == kDeviceStateNotifying));
        assert(!ConversationPerceptionAllowed(state, true));
        assert(WakeFaceMayShow(state, false) ==
            (state == kDeviceStateListening || state == kDeviceStateSpeaking));
        assert(!WakeFaceMayShow(state, true));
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
    for (unsigned mask=0; mask<32; ++mask) {
        const bool initial=mask&1, search=mask&2, stopping=mask&4, pitch=mask&8, wake=mask&16;
        assert(SpeechNeckYieldsToSearch(true,false,initial,search,stopping,pitch,wake) == (mask!=0));
        assert(SpeechNeckYieldsToSearch(true,true,initial,search,stopping,pitch,wake));
        assert(!SpeechNeckYieldsToSearch(false,false,initial,search,stopping,pitch,wake));
        assert(!SpeechNeckYieldsToSearch(false,true,initial,search,stopping,pitch,wake));
    }
}
