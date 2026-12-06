#pragma once
#include <device_state.h>

namespace stackchan::stage1 {
// The local wake reply is part of the conversation, not standalone speech.
constexpr bool ConversationPerceptionAllowed(DeviceState state, bool standalone) {
    return !standalone && (state == kDeviceStateConnecting || state == kDeviceStateListening ||
                            state == kDeviceStateSpeaking || state == kDeviceStateNotifying);
}
// Vision and monitor frames do not own the neck. An exclusive neck
// gesture suppresses corrections, not the conversation's camera requests.
enum class ConversationPerceptionMode { Blocked, ObserveOnly, Track };
constexpr ConversationPerceptionMode ResolveConversationPerception(
    DeviceState state, bool standalone, bool low_battery, bool neck_busy) {
    if (low_battery || !ConversationPerceptionAllowed(state, standalone))
        return ConversationPerceptionMode::Blocked;
    return neck_busy ? ConversationPerceptionMode::ObserveOnly : ConversationPerceptionMode::Track;
}
constexpr bool WakeFaceMayShow(DeviceState state, bool standalone) {
    return !standalone && (state == kDeviceStateListening || state == kDeviceStateSpeaking);
}
constexpr bool SpeechNeckYieldsToSearch(bool conversation_active, bool local_reply,
                                       bool initial_view, bool search, bool stopping,
                                       bool pitch_search, bool wake_pitch) {
    return conversation_active &&
        (local_reply || initial_view || search || stopping || pitch_search || wake_pitch);
}
} // namespace stackchan::stage1
