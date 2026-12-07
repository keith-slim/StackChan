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
