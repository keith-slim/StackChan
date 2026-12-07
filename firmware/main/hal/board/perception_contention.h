#pragma once
#include <cstdint>

namespace stackchan::contention {
// Lifetime is owned by the perception worker, not the audio callbacks.
class Session {
public:
    Session();
    ~Session();
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    void Finish();
private:
    bool owns_ = false;
};
// Only the perception worker samples the heap, outside the trace lock.
void SampleEnomem(int64_t at_us);
} // namespace stackchan::contention
