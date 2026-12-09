#pragma once
#include <algorithm>

namespace stackchan::stage1 {
// Visual evidence belongs to the perception worker, not to the actuator.
enum class SearchSide : int { Left = -1, Unknown = 0, Right = 1 };
constexpr SearchSide ObservedPersonSide(float center_x, bool face) {
    const float deadband = face ? 0.025f : 0.05f;
    return center_x - 0.5f < -deadband ? SearchSide::Left :
           center_x - 0.5f > deadband ? SearchSide::Right : SearchSide::Unknown;
}

// A complete request travels in the existing atomic search mailbox.
// Resume has no DOA offset. Retries keep the same visual side.
constexpr int kSearchZero = 1001;
constexpr int kSearchResume = 1002;
constexpr int kSearchResumeUnknown = 1003;
constexpr int EncodeInitialSearch(int yaw_delta) {
    return yaw_delta == 0 ? kSearchZero : std::clamp(yaw_delta, -700, 700);
}
constexpr int EncodeResumeSearch(SearchSide side) {
    return side == SearchSide::Left ? -kSearchResume :
           side == SearchSide::Right ? kSearchResume : kSearchResumeUnknown;
}
struct PersonSearchRequest {
    bool resume;
    int delta;
    SearchSide side;
    constexpr int Direction(int last_command_direction) const {
        if (!resume) return delta < 0 ? -1 : 1;
        if (side != SearchSide::Unknown) return static_cast<int>(side);
        return last_command_direction < 0 ? -1 : 1;
    }
};
constexpr PersonSearchRequest DecodePersonSearch(int request) {
    if (request == kSearchResume || request == -kSearchResume)
        return {true, 0, request < 0 ? SearchSide::Left : SearchSide::Right};
    if (request == kSearchResumeUnknown) return {true, 0, SearchSide::Unknown};
    return {false, request == kSearchZero ? 0 : request, SearchSide::Unknown};
}
} // namespace stackchan::stage1
