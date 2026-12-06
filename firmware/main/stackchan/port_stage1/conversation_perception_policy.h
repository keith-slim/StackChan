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
// Reserve neck control for search/tracking throughout the conversation,
// including the intervals between face/body corrections.
constexpr bool SpeechNeckYieldsToTracking(DeviceState state, bool standalone) {
    return ConversationPerceptionAllowed(state, standalone);
}
} // namespace stackchan::stage1
