#include <cassert>
#include <vector>
#include "stackchan/port_stage1/wake_audio_capture.h"

using namespace micro_wake_word;

int main() {
    AudioCapture ring;
    std::vector<int16_t> storage(CaptureSamples), output(CaptureSamples);
    std::vector<int16_t> source(CaptureSamples * 2 + 17);
    for (size_t i = 0; i < source.size(); ++i)
        source[i] = static_cast<int16_t>(i % 30001);
    assert(!ring.Available() && ring.Copy(output.data(), output.size()) == 0);
    ring.Attach(storage.data());
    assert(ring.Available() && ring.Size() == 0);
    ring.Append(source.data(), 512);
    assert(ring.Copy(output.data(), output.size()) == 512);
    assert(std::equal(output.begin(), output.begin() + 512, source.begin()));
    for (size_t pos = 512; pos < source.size(); ) {
        const size_t n = std::min<size_t>(512, source.size() - pos);
        ring.Append(source.data() + pos, n);
        pos += n;
    }
    assert(ring.Size() == CaptureSamples);
    assert(ring.Copy(output.data(), output.size()) == CaptureSamples);
    assert(std::equal(output.begin(), output.end(), source.end() - CaptureSamples));
    assert(ring.Copy(output.data(), 17) == 17);
    assert(std::equal(output.begin(), output.begin() + 17, source.end() - 17));
    ring.Clear();
    assert(ring.Copy(output.data(), output.size()) == 0);
    ring.Append(source.data(), source.size());
    assert(ring.Copy(output.data(), output.size()) == CaptureSamples);
    assert(std::equal(output.begin(), output.end(), source.end() - CaptureSamples));
    // A training recording stops at capacity and keeps the oldest samples.
    LinearAudioCapture linear;
    int16_t guarded[7] = {-123, 0, 0, 0, 0, 0, -456};
    const int16_t first[] = {1, 2, 3};
    const int16_t second[] = {4, 5, 6, 7};
    linear.Append(first, 3);
    assert(linear.Size() == 0 && !linear.Full());
    linear.Attach(guarded + 1, 5);
    linear.Append(first, 3);
    assert(linear.Size() == 3 && !linear.Full());
    linear.Append(second, 4);
    assert(linear.Size() == 5 && linear.Full());
    linear.Append(second, 4);
    const int16_t expected[] = {1, 2, 3, 4, 5};
    assert(std::equal(guarded + 1, guarded + 6, expected));
    assert(guarded[0] == -123 && guarded[6] == -456);
    linear.Attach(nullptr, 5);
    assert(linear.Size() == 0 && linear.Capacity() == 0 && !linear.Full());
    uint8_t header[WavHeaderBytes]{};
    WriteWavHeader(header, CaptureSamples);
    const auto u32 = [&](size_t pos) {
        uint32_t n = 0;
        for (size_t i = 0; i < 4; ++i) n |= uint32_t(header[pos+i]) << (8*i);
        return n;
    };
    assert(std::memcmp(header, "RIFF", 4) == 0);
    assert(std::memcmp(header + 8, "WAVEfmt ", 8) == 0);
    assert(std::memcmp(header + 36, "data", 4) == 0);
    assert(u32(4) == 64036 && u32(16) == 16 && u32(24) == 16000);
    assert(u32(28) == 32000 && u32(40) == 64000);
    assert(header[20] == 1 && header[22] == 1 && header[32] == 2 && header[34] == 16);
    WriteWavHeader(header, 5);
    assert(u32(4) == 46 && u32(40) == 10);
    WriteWavHeader(header, 60 * 16000);
    assert(u32(4) == 1920036 && u32(40) == 1920000);
    return 0;
}
