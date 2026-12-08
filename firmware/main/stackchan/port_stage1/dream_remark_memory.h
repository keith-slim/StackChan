#pragma once
#include "dream_context.h"
#include <sleep_talk_transcript.h>
#include <cstdio>
#include <cstring>
#include <utility>

// One successful dream + actual sleep-talk pair per nap. The received
// PSRAM buffer is transferred, then prefixed in place (no second text copy).
namespace avatar_dream {
class RemarkMemory {
public:
    void Remember(Motif motif, sleep_transcript::Text text) {
        const char* name = Name(motif);
        if (!name) return; // a later dreamless talk must not erase a valid pair
        Clear();
        if (!text || !text.get()[0]) return;
        char prefix[64];
        const int n = std::snprintf(prefix, sizeof(prefix), "夢：%s\n寝言：", name);
        const size_t length = std::strlen(text.get());
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(prefix) ||
            static_cast<size_t>(n) + length >= sleep_transcript::Capacity) return;
        std::memmove(text.get() + n, text.get(), length + 1);
        std::memcpy(text.get(), prefix, static_cast<size_t>(n));
        motif_ = motif;
        payload_ = std::move(text);
    }
    void Clear() { payload_.reset(); motif_ = Motif::None; }
    Motif Dream() const { return motif_; }
    const char* Payload() const { return payload_.get(); }
private:
    Motif motif_ = Motif::None;
    sleep_transcript::Text payload_;
};
} // namespace avatar_dream
