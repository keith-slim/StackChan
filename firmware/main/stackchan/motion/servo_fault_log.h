#pragma once
#include "../events/core/event_base.h"
#include <cstdint>

namespace stackchan::motion {
// Receipt belongs to the command, not to the currently active UI event.
struct CommandIdentity {
    events::Token event{};
    uint32_t revision = 0;
    bool operator==(const CommandIdentity& other) const {
        return event == other.event && revision == other.revision;
    }
};
struct ServoFaultSample {
    CommandIdentity command{};
    uint32_t at = 0;
    int target = -1, actual = -1;
    uint32_t actual_age = 0;
    uint8_t error = 0;
    uint8_t address = 0, rx_id = 0, rx_length = 0, long_read = 0;
};
// A fixed-size per-operation accumulator. First failure is immediate;
// repeats are batched only when their actual command and error match.
class ServoFaultLog {
public:
    template<class Emit>
    void Record(ServoFaultSample sample, uint32_t count, Emit emit) {
        if (!count) return;
        if (!valid_ || !(last_.command == sample.command) ||
            last_.error != sample.error || last_.long_read != sample.long_read || sample.at - last_.at >= kPeriodMs) {
            Flush(emit);
            valid_ = true;
            last_ = sample;
            emit(sample, sample.at, count);
            return;
        }
        if (!pending_) first_ = sample.at;
        pending_ += count;
        last_ = sample;
        if (sample.at - first_ >= kPeriodMs) Flush(emit);
    }
    template<class Emit>
    void FlushDue(uint32_t now, Emit emit) {
        if (pending_ && now - first_ >= kPeriodMs) Flush(emit);
    }
    template<class Emit>
    void Flush(Emit emit) {
        if (pending_) emit(last_, first_, pending_);
        pending_ = 0;
    }
private:
    static constexpr uint32_t kPeriodMs = 10000;
    ServoFaultSample last_{};
    uint32_t first_ = 0, pending_ = 0;
    bool valid_ = false;
};
} // namespace stackchan::motion
