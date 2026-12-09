#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stackchan/port_stage1/perception_mailbox.h>

namespace stackchan::perception_transport {
// Choose from the actual captured dimensions, not a pending Web preference.
inline constexpr int64_t kQvgaBudgetUs = 150000;
inline constexpr int64_t kVgaBudgetUs = 600000;
inline constexpr int64_t kReplyReserveUs = 80000;
constexpr bool Large(int width, int height) {
    return width > 0 && height > 0 && int64_t(width)*height > 320*240;
}
constexpr int64_t BudgetUs(int width, int height) {
    return Large(width,height) ? kVgaBudgetUs : kQvgaBudgetUs;
}
constexpr uint32_t AgeMs(int width, int height) {
    return Large(width,height) ? stage1::kPerceptionVgaMaxAgeMs : stage1::kPerceptionMaxAgeMs;
}
constexpr int64_t SendDeadline(int64_t started, int64_t image_deadline, int width, int height) {
    return std::min(started + BudgetUs(width,height),
        image_deadline - (Large(width,height) ? kReplyReserveUs : 0));
}
// One staged MJPEG image may be captured while a prior image is being
// inferred. A RAW transfer and a congestion backoff keep the old gate.
constexpr bool CaptureAllowed(bool blocked, bool mjpeg, bool in_flight) {
    return !blocked || (mjpeg && in_flight);
}
enum class Stage { Empty, Captured, Encoded };
enum class Action { Capture, Encode, Send, Wait, Discard };
constexpr Action Next(Stage stage, bool compatible, bool fresh, bool reply_blocked) {
    if (stage == Stage::Empty) return Action::Capture;
    if (!compatible || !fresh) return Action::Discard;
    if (reply_blocked) return Action::Wait;
    return stage == Stage::Captured ? Action::Encode : Action::Send;
}
struct ReplyGate {
    int64_t until_us = 0;
    unsigned long frame = 0;
    uint32_t generation = 0;
    constexpr bool Blocks(int64_t now, uint32_t current) const {
        return now < until_us && generation == current;
    }
    void Sent(unsigned long id, uint32_t gen, int64_t until) {
        frame = id; generation = gen; until_us = until;
    }
    void Dropped(uint32_t gen, int64_t until) { Sent(0, gen, until); }
    void Received(unsigned long id) {
        if (frame && id >= frame) *this = {};
    }
};
} // namespace stackchan::perception_transport
