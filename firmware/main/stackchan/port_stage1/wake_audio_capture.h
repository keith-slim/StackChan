#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace micro_wake_word {
inline constexpr size_t CaptureSamples = 32000; // 2 seconds at 16 kHz
inline constexpr size_t WavHeaderBytes = 44;

// Caller owns storage and serializes access. No allocation in Append/Copy.
class AudioCapture {
public:
    void Attach(int16_t* data) { data_ = data; Clear(); }
    bool Available() const { return data_ != nullptr; }
    size_t Size() const { return used_; }
    void Clear() { write_ = used_ = 0; }
    void Append(const int16_t* src, size_t count) {
        if (!data_ || !src || !count) return;
        if (count >= CaptureSamples) {
            src += count - CaptureSamples;
            std::memcpy(data_, src, CaptureSamples * sizeof(int16_t));
            write_ = 0;
            used_ = CaptureSamples;
            return;
        }
        const size_t first = std::min(count, CaptureSamples - write_);
        std::memcpy(data_ + write_, src, first * sizeof(int16_t));
        if (count > first)
            std::memcpy(data_, src + first, (count - first) * sizeof(int16_t));
        write_ = (write_ + count) % CaptureSamples;
        used_ = std::min(CaptureSamples, used_ + count);
    }
    size_t Copy(int16_t* dst, size_t capacity) const {
        if (!data_ || !dst || !capacity) return 0;
        const size_t n = std::min(used_, capacity);
        const size_t start = (write_ + CaptureSamples - n) % CaptureSamples;
        const size_t first = std::min(n, CaptureSamples - start);
        std::memcpy(dst, data_ + start, first * sizeof(int16_t));
        if (n > first)
            std::memcpy(dst + first, data_, (n - first) * sizeof(int16_t));
        return n;
    }
private:
    int16_t* data_ = nullptr;
    size_t write_ = 0, used_ = 0;
};

// Fixed-length recording; unlike the recent-audio ring it never overwrites.
class LinearAudioCapture {
public:
    void Attach(int16_t* data, size_t capacity) {
        data_ = data; capacity_ = data ? capacity : 0; used_ = 0;
    }
    size_t Size() const { return used_; }
    size_t Capacity() const { return capacity_; }
    bool Full() const { return capacity_ && used_ == capacity_; }
    void Append(const int16_t* src, size_t count) {
        if (!data_ || !src || !count) return;
        const size_t n = std::min(count, capacity_ - used_);
        if (n) std::memcpy(data_ + used_, src, n * sizeof(int16_t));
        used_ += n;
    }
private:
    int16_t* data_ = nullptr;
    size_t capacity_ = 0, used_ = 0;
};

// Explicit little-endian PCM RIFF header, independent of struct packing.
inline void WriteWavHeader(uint8_t* header, size_t samples) {
    const uint32_t bytes = static_cast<uint32_t>(samples * sizeof(int16_t));
    auto put16 = [&](size_t pos, uint16_t v) {
        header[pos] = static_cast<uint8_t>(v);
        header[pos + 1] = static_cast<uint8_t>(v >> 8);
    };
    auto put32 = [&](size_t pos, uint32_t v) {
        for (size_t i = 0; i < 4; ++i)
            header[pos + i] = static_cast<uint8_t>(v >> (8 * i));
    };
    std::memcpy(header, "RIFF", 4);
    put32(4, 36 + bytes);
    std::memcpy(header + 8, "WAVEfmt ", 8);
    put32(16, 16);
    put16(20, 1); // PCM
    put16(22, 1); // mono
    put32(24, 16000);
    put32(28, 32000);
    put16(32, 2);
    put16(34, 16);
    std::memcpy(header + 36, "data", 4);
    put32(40, bytes);
}
}
