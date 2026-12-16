#include <cassert>
#include <cstdio>
#include "stackchan/speech_mouth.h"

using namespace stackchan::speech_mouth;

int main() {
    // PCM arriving before (or without) a SPEAKING status still drives mouth.
    SetPlaying(false);
    Observe(2500, 1000);
    assert(Fresh(1000));
    assert(Opening(1000) == 50);
    // A late SPEAKING status must not erase the live sample.
    SetPlaying(true);
    assert(Opening(1100) == 50);
    // Freshness window bounds the mouth after PCM stops.
    assert(Fresh(1250));
    assert(!Fresh(1251));
    assert(Opening(1251) == 0);
    // Status end does not block buffered PCM that is still playing.
    SetPlaying(false);
    Observe(5000, 2000);
    assert(Opening(2000) == 100);
    std::puts("speech_mouth_test ok");
    return 0;
}
