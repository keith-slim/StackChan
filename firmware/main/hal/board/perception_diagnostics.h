#pragma once
#include <cstdint>
#include <cstddef>
namespace stackchan::perception_diag {
// ESP timer runtime statistics are microseconds (U32, modulo arithmetic).
constexpr uint32_t Delta(uint32_t now,uint32_t before) { return now-before; }
constexpr unsigned BusyTenths(uint32_t idle,uint32_t elapsed) {
    return elapsed ? static_cast<unsigned>(1000ULL*(elapsed-(idle>elapsed?elapsed:idle))/elapsed) : 0;
}
struct SendTiming {
    uint32_t api_us=0, api_max_us=0, wait_us=0;
    unsigned calls=0, pressure=0;
    const char* stop="none";
    void Api(uint32_t us) {
        ++calls;
        api_us+=us;
        if(us>api_max_us) api_max_us=us;
    }
};
struct Metric {
    uint64_t total=0;
    unsigned count=0, max=0;
    void Add(unsigned n) { total+=n; ++count; if(n>max) max=n; }
    unsigned Mean() const { return count ? static_cast<unsigned>(total/count) : 0; }
};
struct FrameStats {
    void Jpeg(unsigned quality, unsigned bytes, unsigned elapsed, unsigned process,
              unsigned copy, unsigned reuse, bool ok, unsigned mode, bool fallback);
    void Send(bool ok, bool policy, unsigned capture, unsigned send, unsigned copy, unsigned discard,
              unsigned wait_us, unsigned buffer_us, bool prefetched, bool zero_copy);
    void Result(bool usable, bool face, bool body, unsigned age);
    void Receive(unsigned elapsed_us);
    void Report(bool final);
private:
    int64_t start_us_=-1;
    unsigned quality_=0, jpeg_fail_=0, reused_=0, sent_=0, dropped_=0, policy_=0;
    unsigned dual_=0, block_=0, fallback_=0;
    unsigned discarded_=0, usable_=0, face_=0, body_=0, none_=0, rejected_=0, prefetched_=0, zero_copy_=0;
    Metric jpeg_, process_, jpeg_copy_, scan_, capture_, send_, capture_copy_, age_, rx_, dq_, buffer_;
    void Begin();
};
class CpuSampler {
public:
    ~CpuSampler();
    CpuSampler()=default;
    CpuSampler(const CpuSampler&)=delete;
    CpuSampler& operator=(const CpuSampler&)=delete;
    void Poll(int state);
private:
    struct Storage;
    Storage* data_=nullptr;
    int64_t next_us_=0;
    int previous_state_=-1;
    int previous_ps_=-2;
    bool allocation_failed_=false;
};
}
