#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace stackchan::stage1::event_log {
// Keep the persisted Entry layout unchanged. Split only at UTF-8 boundaries,
// and normalize ASCII control characters so text cannot forge a log header.
// No heap allocation, no console recursion, no storage access.
template<size_t Capacity, class Record>
void ForEachSpeechText(uint32_t id, const char* kind, const char* text, Record record) {
    if (!id || !kind || !text || !*text) return;
    char line[Capacity];
    const int written = std::snprintf(line, sizeof(line),
        "[SPEECH] kind=%s phase=subtitle managed_id=%lu text=",
        kind, static_cast<unsigned long>(id));
    if (written < 0 || static_cast<size_t>(written) + 4 >= Capacity) return;
    const size_t prefix = static_cast<size_t>(written);
    const size_t room = Capacity - prefix - 1;
    while (*text) {
        size_t n = 0;
        while (n < room && text[n]) ++n;
        while (n && (static_cast<unsigned char>(text[n]) & 0xc0) == 0x80) --n;
        if (!n) break;
        for (size_t i = 0; i < n; ++i) {
            const auto c = static_cast<unsigned char>(text[i]);
            line[prefix + i] = c < 0x20 || c == 0x7f ? ' ' : text[i];
        }
        line[prefix+n] = '\0';
        record(line);
        text += n;
    }
}
} // namespace stackchan::stage1::event_log
