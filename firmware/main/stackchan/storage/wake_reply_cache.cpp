#include "cores3_sd.h"
#include "audio/wake_reply_cache.h"
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

namespace {
using wake_reply::LoadResult;
using wake_reply::Pcm;

// Same bounded PCM/checksum format as S3; distinct filename for this device.
struct Header {
    uint32_t magic = 0x57414348U, version = 1, rate = wake_reply::Rate;
    uint32_t samples = 0, checksum = 0;
    char text[wake_reply::TextBytes] = {};
};
uint32_t Checksum(const int16_t* pcm, size_t count) {
    uint32_t hash = 2166136261U;
    for (size_t i = 0; i < count; ++i) {
        const auto sample = static_cast<uint16_t>(pcm[i]);
        hash = (hash ^ (sample & 0xffU)) * 16777619U;
        hash = (hash ^ (sample >> 8)) * 16777619U;
    }
    return hash;
}
bool Valid(const Header& h, const char* text) {
    return text && *text && h.magic == 0x57414348U && h.version == 1 &&
        h.rate == wake_reply::Rate && h.samples && h.samples <= wake_reply::MaxSamples &&
        std::memchr(h.text, 0, sizeof(h.text)) && std::strcmp(h.text, text) == 0;
}
std::string Path(const char* root) { return std::string(root) + "/stackchan-wake-reply.bin"; }
LoadResult Read(const std::string& path, const char* text, Pcm& pcm) {
    pcm.count = 0;
    FILE* file = std::fopen(path.c_str(), "rb");
    if (!file) return errno == ENOENT ? LoadResult::Missing : LoadResult::Unavailable;
    Header h{};
    LoadResult result = LoadResult::Missing;
    if (std::fread(&h, 1, sizeof(h), file) == sizeof(h) && Valid(h, text)) {
        if (!pcm.Reserve(h.samples)) result = LoadResult::Unavailable;
        else if (std::fread(pcm.data, sizeof(int16_t), h.samples, file) == h.samples &&
                 std::fgetc(file) == EOF && !std::ferror(file) &&
                 Checksum(pcm.data, h.samples) == h.checksum) {
            pcm.count = h.samples;
            result = LoadResult::Found;
        }
    }
    if (std::ferror(file)) result = LoadResult::Unavailable;
    if (std::fclose(file) != 0) result = LoadResult::Unavailable;
    if (result != LoadResult::Found) pcm.count = 0;
    return result;
}
bool Verify(const std::string& path, const Header& expected, const Pcm& audio) {
    FILE* file = std::fopen(path.c_str(), "rb");
    if (!file) return false;
    Header actual{};
    bool ok = std::fread(&actual, 1, sizeof(actual), file) == sizeof(actual) &&
        Valid(actual, expected.text) && actual.samples == expected.samples &&
        actual.checksum == expected.checksum;
    int16_t chunk[256];
    for (size_t at = 0; ok && at < audio.count;) {
        const size_t count = std::min<size_t>(256, audio.count - at);
        ok = std::fread(chunk, sizeof(int16_t), count, file) == count &&
            std::memcmp(chunk, audio.data + at, count * sizeof(int16_t)) == 0;
        at += count;
    }
    ok = ok && std::fgetc(file) == EOF && !std::ferror(file);
    if (std::fclose(file) != 0) ok = false;
    return ok;
}
bool Remove(const std::string& path) {
    return std::remove(path.c_str()) == 0 || errno == ENOENT;
}
bool Save(const char* root, const char* text, const Pcm& pcm) {
    if (!text || !*text || std::strlen(text) >= wake_reply::TextBytes ||
        !pcm.data || !pcm.count || pcm.count > wake_reply::MaxSamples) return false;
    const auto path = Path(root), stage = path + ".stage", backup = path + ".bak";
    Header h{};
    std::strcpy(h.text, text);
    h.samples = static_cast<uint32_t>(pcm.count);
    h.checksum = Checksum(pcm.data, pcm.count);
    FILE* file = std::fopen(stage.c_str(), "wb");
    if (!file) return false;
    bool ok = std::fwrite(&h, 1, sizeof(h), file) == sizeof(h) &&
        std::fwrite(pcm.data, sizeof(int16_t), pcm.count, file) == pcm.count &&
        std::fflush(file) == 0 && fsync(fileno(file)) == 0;
    if (std::fclose(file) != 0) ok = false;
    if (!ok || !Verify(stage, h, pcm)) {
        Remove(stage);
        return false;
    }
    // Keep the old generation until the staged data is fully verified.
    struct stat info{};
    bool moved = false;
    if (stat(path.c_str(), &info) == 0) {
        if (!S_ISREG(info.st_mode) || !Remove(backup) ||
            std::rename(path.c_str(), backup.c_str()) != 0) {
            Remove(stage);
            return false;
        }
        moved = true;
    } else if (errno != ENOENT) {
        Remove(stage);
        return false;
    }
    if (std::rename(stage.c_str(), path.c_str()) != 0) {
        if (moved) std::rename(backup.c_str(), path.c_str());
        Remove(stage);
        return false;
    }
    if (!Verify(path, h, pcm)) {
        Remove(path);
        if (moved) std::rename(backup.c_str(), path.c_str());
        return false;
    }
    return true;
}
} // namespace

extern "C" wake_reply::LoadResult stackchan_wake_reply_load(const char* text, Pcm& pcm) {
    struct Job { const char* text; Pcm* pcm; LoadResult result; } job{text, &pcm, LoadResult::Unavailable};
    const bool mounted = stackchan::sd::WithMountedCard([](const char* root, void* context) {
        auto& j = *static_cast<Job*>(context);
        const auto path = Path(root);
        const auto first = Read(path, j.text, *j.pcm);
        if (first == LoadResult::Found) { j.result = first; return true; }
        const auto second = Read(path + ".bak", j.text, *j.pcm);
        j.result = second == LoadResult::Found ? second :
            first == LoadResult::Unavailable || second == LoadResult::Unavailable ?
            LoadResult::Unavailable : LoadResult::Missing;
        return true;
    }, &job);
    if (!mounted) { pcm.count = 0; return LoadResult::Unavailable; }
    return job.result;
}

extern "C" bool stackchan_wake_reply_save(const char* text, const Pcm& pcm) {
    struct Job { const char* text; const Pcm* pcm; } job{text, &pcm};
    return stackchan::sd::WithMountedCard([](const char* root, void* context) {
        const auto& j = *static_cast<const Job*>(context);
        return Save(root, j.text, *j.pcm);
    }, &job, true);
}
