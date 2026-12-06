#pragma once
#include <device_state.h>

namespace stackchan::stage1 {
// The local wake reply is part of the conversation, not standalone speech.
constexpr bool ConversationPerceptionAllowed(DeviceState state, bool standalone) {
    return !standalone && (state == kDeviceStateConnecting || state == kDeviceStateListening ||
                            state == kDeviceStateSpeaking || state == kDeviceStateNotifying);
}
constexpr bool WakeFaceMayShow(DeviceState state, bool standalone) {
    return !standalone && (state == kDeviceStateListening || state == kDeviceStateSpeaking);
}
constexpr bool SpeechNeckYieldsToSearch(bool conversation_speaking, bool local_reply,
                                       bool initial_view, bool search, bool stopping,
                                       bool pitch_search, bool wake_pitch) {
    return conversation_speaking &&
        (local_reply || initial_view || search || stopping || pitch_search || wake_pitch);
}
} // namespace stackchan::stage1
