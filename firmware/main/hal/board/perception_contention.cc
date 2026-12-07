#include "perception_contention.h"
#include "audio/contention_trace.h"
#include <device_state.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <new>

namespace stackchan::contention {
namespace {
constexpr char kTag[] = "PerceptionContention";
constexpr int64_t kBinUs = 10000;
constexpr unsigned kBins = 12000; // 120 seconds, never silently overwrite
constexpr unsigned kSampleStride = 10;
constexpr unsigned kMaxSpanBins = 32; // bound time in the critical section
constexpr unsigned kKinds = static_cast<unsigned>(Kind::Count);
constexpr unsigned Id(Kind k) { return static_cast<unsigned>(k); }
constexpr unsigned Bit(Kind k) { return 1u << Id(k); }
constexpr const char* kNames[] = {"mic","encode","decode","output","tx","rx","rtp","wait"};
static_assert(kKinds == 8);
struct Bin {
    uint16_t us[kKinds];
    uint16_t rtp_calls, rtp_errors, enomem, tx_errors;
    uint32_t tx_bytes, rx_bytes, rtp_bytes;
    uint8_t mask, state; // state+1, 0 unknown, 255 mixed
};
struct HeapSample {
    unsigned bin_plus_one;
    unsigned internal, largest, dma, dma_largest;
};
struct Totals {
    uint64_t calls[kKinds], bytes[kKinds], wall_us[kKinds];
    unsigned errors[kKinds];
};
struct Group {
    unsigned bins, rtp_calls, rtp_errors, enomem, tx_errors;
    uint64_t tx_bytes, rx_bytes, rtp_bytes;
    uint64_t us[kKinds];
    unsigned samples, min_internal, min_largest, min_dma, min_dma_largest;
};
struct Storage {
    int64_t start_us;
    unsigned used, omitted, clipped, saturated;
    unsigned samples;
    int64_t last_sample_us;
    uint64_t sample_us;
    Totals total;
    Group groups[24];
    Bin bins[kBins];
    HeapSample heap[kBins/kSampleStride];
};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> active{false};
Storage* storage = nullptr;

void Add16(uint16_t& target, unsigned value, Storage& s) {
    const unsigned sum=static_cast<unsigned>(target)+value;
    if(sum>UINT16_MAX) ++s.saturated;
    target=static_cast<uint16_t>(std::min<unsigned>(sum,UINT16_MAX));
}
void SetState(Bin& b, int state) {
    if(state<0 || state>=254) return;
    const auto v=static_cast<uint8_t>(state+1);
    if(!b.state) b.state=v;
    else if(b.state!=v) b.state=255;
}
bool Has(const Bin& b, Kind kind) { return (b.mask&Bit(kind))!=0; }
unsigned GroupId(const Bin& b) {
    unsigned state=0;
    if(b.state==static_cast<int>(kDeviceStateListening)+1) state=1;
    else if(b.state==static_cast<int>(kDeviceStateSpeaking)+1) state=2;
    const unsigned net=(Has(b,Kind::Tx)?1:0)|(Has(b,Kind::Rx)?2:0);
    const unsigned codec=Has(b,Kind::Encode)||Has(b,Kind::Decode);
    return state*8+net*2+codec;
}
int GroupState(unsigned i) {
    return i/8==1?static_cast<int>(kDeviceStateListening):
        i/8==2?static_cast<int>(kDeviceStateSpeaking):-1;
}
unsigned long long U(uint64_t v) { return static_cast<unsigned long long>(v); }

void AddSpan(Storage& s, unsigned kind, int64_t start_us, int64_t end_us,
             size_t bytes, int error, int state) {
    if(start_us<s.start_us || end_us<start_us) return;
    const int64_t limit=s.start_us+kBins*kBinUs;
    if(start_us>=limit) { ++s.omitted; return; }
    const bool complete=end_us<limit;
    if(!complete) ++s.omitted;
    const auto last_us=std::min(end_us,limit-1);
    const auto last=static_cast<unsigned>((last_us-s.start_us)/kBinUs);
    auto first=static_cast<unsigned>((start_us-s.start_us)/kBinUs);
    if(last-first>=kMaxSpanBins) {
        first=last-kMaxSpanBins+1;
        ++s.clipped;
    }
    s.used=std::max(s.used,last+1);
    for(unsigned i=first;i<=last;++i) {
        auto& b=s.bins[i];
        const int64_t begin=s.start_us+i*kBinUs;
        const auto duration=std::max<int64_t>(0,std::min(end_us,begin+kBinUs)-std::max(start_us,begin));
        // Mark zero-length completions too; counts and bytes belong to the
        // completion bin, not to every bin crossed by a single call.
        if(duration || (complete && i==last)) {
            b.mask|=static_cast<uint8_t>(1u<<kind);
            SetState(b,state);
            Add16(b.us[kind],static_cast<unsigned>(duration),s);
        }
    }
    if(!complete) return;
    ++s.total.calls[kind];
    s.total.bytes[kind]+=bytes;
    s.total.wall_us[kind]+=static_cast<uint64_t>(end_us-start_us);
    if(error) ++s.total.errors[kind];
    auto& b=s.bins[last];
    if(kind==Id(Kind::Rtp)) {
        Add16(b.rtp_calls,1,s);
        if(error) Add16(b.rtp_errors,1,s);
        if(error==ENOMEM) Add16(b.enomem,1,s);
        b.rtp_bytes+=static_cast<uint32_t>(bytes);
    } else if(kind==Id(Kind::Tx)) {
        b.tx_bytes+=static_cast<uint32_t>(bytes);
        if(error) Add16(b.tx_errors,1,s);
    } else if(kind==Id(Kind::Rx)) {
        b.rx_bytes+=static_cast<uint32_t>(bytes);
    }
}

void Report(Storage& s, int64_t end_us) {
    constexpr auto r=Id(Kind::Rtp), w=Id(Kind::Wait);
    for(unsigned i=0;i<s.used;++i) {
        const auto& b=s.bins[i];
        if(!Has(b,Kind::Rtp) && !Has(b,Kind::Wait)) continue;
        auto& g=s.groups[GroupId(b)];
        ++g.bins;
        g.rtp_calls+=b.rtp_calls; g.rtp_errors+=b.rtp_errors;
        g.enomem+=b.enomem; g.tx_errors+=b.tx_errors;
        g.tx_bytes+=b.tx_bytes; g.rx_bytes+=b.rx_bytes; g.rtp_bytes+=b.rtp_bytes;
        for(unsigned k=0;k<kKinds;++k) g.us[k]+=b.us[k];
    }
    for(const auto& m:s.heap) if(m.bin_plus_one) {
        auto& g=s.groups[GroupId(s.bins[m.bin_plus_one-1])];
        if(!g.samples++) {
            g.min_internal=m.internal; g.min_largest=m.largest;
            g.min_dma=m.dma; g.min_dma_largest=m.dma_largest;
        } else {
            g.min_internal=std::min(g.min_internal,m.internal);
            g.min_largest=std::min(g.min_largest,m.largest);
            g.min_dma=std::min(g.min_dma,m.dma);
            g.min_dma_largest=std::min(g.min_dma_largest,m.dma_largest);
        }
    }
    ESP_LOGI(kTag,"[TRACK_CONTEND] span_ms=%lld start_ms=%lld bins=%u omitted=%u clipped=%u sat=%u",
        static_cast<long long>((end_us-s.start_us)/1000),static_cast<long long>(s.start_us/1000),
        s.used,s.omitted,s.clipped,s.saturated);
    ESP_LOGI(kTag,"[TRACK_CONTEND] bin_ms=10 cap_ms=120000 psram=%u heap_samples=%u heap_us=%llu",
        static_cast<unsigned>(sizeof(Storage)),s.samples,U(s.sample_us));
    for(unsigned k=0;k<kKinds;++k) {
        ESP_LOGI(kTag,"[TRACK_CONTEND] kind=%s calls=%llu bytes=%llu wall_us=%llu errors=%u",
            kNames[k],U(s.total.calls[k]),U(s.total.bytes[k]),U(s.total.wall_us[k]),s.total.errors[k]);
    }
    for(unsigned i=0;i<24;++i) {
        const auto& g=s.groups[i];
        if(!g.bins) continue;
        const int state=GroupState(i);
        const unsigned net=(i/2)%4, codec=i%2;
        ESP_LOGI(kTag,"[TRACK_CONTEND] state=%d net=%u codec=%u bins=%u calls=%u errors=%u enomem=%u",
            state,net,codec,g.bins,g.rtp_calls,g.rtp_errors,g.enomem);
        ESP_LOGI(kTag,"[TRACK_CONTEND] state=%d net=%u codec=%u rtp_bytes=%llu rtp_us=%llu wait_us=%llu",
            state,net,codec,U(g.rtp_bytes),U(g.us[r]),U(g.us[w]));
        ESP_LOGI(kTag,"[TRACK_CONTEND] state=%d net=%u codec=%u tx_bytes=%llu rx_bytes=%llu tx_errors=%u",
            state,net,codec,U(g.tx_bytes),U(g.rx_bytes),g.tx_errors);
        ESP_LOGI(kTag,"[TRACK_CONTEND] state=%d net=%u codec=%u tx_us=%llu rx_us=%llu enc_us=%llu dec_us=%llu",
            state,net,codec,U(g.us[Id(Kind::Tx)]),U(g.us[Id(Kind::Rx)]),
            U(g.us[Id(Kind::Encode)]),U(g.us[Id(Kind::Decode)]));
        if(g.samples) ESP_LOGI(kTag,"[TRACK_CONTEND] state=%d net=%u codec=%u samples=%u min_internal=%u min_largest=%u min_dma=%u min_dma_largest=%u",
            state,net,codec,g.samples,g.min_internal,g.min_largest,g.min_dma,g.min_dma_largest);
    }
    // At most twelve one-second intervals, each represented by the
    // 10ms bin with most ENOMEMs, not a high-volume packet trace.
    unsigned selected[12]{}, count=0;
    for(unsigned i=0;i<s.used;++i) {
        if(!s.bins[i].enomem) continue;
        unsigned j=0;
        for(;j<count;++j) if(selected[j]/100==i/100) break;
        if(j<count) {
            if(s.bins[i].enomem>s.bins[selected[j]].enomem) selected[j]=i;
        } else if(count<12) selected[count++]=i;
        else {
            unsigned worst=0;
            for(unsigned k=1;k<count;++k)
                if(s.bins[selected[k]].enomem<s.bins[selected[worst]].enomem) worst=k;
            if(s.bins[i].enomem>s.bins[selected[worst]].enomem) selected[worst]=i;
        }
    }
    // At most 12 entries. Avoid libstdc++'s 16-element insertion-sort
    // threshold triggering -Warray-bounds on this small fixed array.
    for(unsigned j=1;j<count && j<12;++j) {
        const unsigned value=selected[j];
        unsigned k=j;
        while(k>0 && selected[k-1]>value) {
            selected[k]=selected[k-1];
            --k;
        }
        selected[k]=value;
    }
    for(unsigned j=0;j<count;++j) {
        const unsigned i=selected[j];
        const auto& b=s.bins[i];
        ESP_LOGI(kTag,"[TRACK_CONTEND] t_ms=%u state=%d calls=%u enomem=%u rtp_us=%u wait_us=%u",
            i*10,b.state&&b.state!=255?static_cast<int>(b.state)-1:-1,
            static_cast<unsigned>(b.rtp_calls),static_cast<unsigned>(b.enomem),
            static_cast<unsigned>(b.us[r]),static_cast<unsigned>(b.us[w]));
        ESP_LOGI(kTag,"[TRACK_CONTEND] t_ms=%u mic_us=%u enc_us=%u dec_us=%u out_us=%u tx_us=%u rx_us=%u",
            i*10,static_cast<unsigned>(b.us[Id(Kind::Mic)]),static_cast<unsigned>(b.us[Id(Kind::Encode)]),
            static_cast<unsigned>(b.us[Id(Kind::Decode)]),static_cast<unsigned>(b.us[Id(Kind::Output)]),
            static_cast<unsigned>(b.us[Id(Kind::Tx)]),static_cast<unsigned>(b.us[Id(Kind::Rx)]));
    }
}
} // namespace

Session::Session() {
    auto* memory=heap_caps_malloc(sizeof(Storage),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!memory) {
        ESP_LOGW(kTag,"[TRACK_CONTEND] unavailable=psram bytes=%u",static_cast<unsigned>(sizeof(Storage)));
        return;
    }
    auto* p=new(memory) Storage{};
    p->start_us=esp_timer_get_time();
    p->last_sample_us=-1;
    portENTER_CRITICAL(&mux);
    if(!storage) {
        storage=p;
        owns_=true;
        active.store(true,std::memory_order_release);
    }
    portEXIT_CRITICAL(&mux);
    if(!owns_) { p->~Storage(); heap_caps_free(p); }
}
Session::~Session() { Finish(); }
void Session::Finish() {
    if(!owns_) return;
    owns_=false;
    portENTER_CRITICAL(&mux);
    active.store(false,std::memory_order_release);
    auto* p=storage;
    storage=nullptr;
    portEXIT_CRITICAL(&mux);
    if(p) {
        Report(*p,esp_timer_get_time());
        p->~Storage();
        heap_caps_free(p);
    }
}

void SampleEnomem(int64_t at_us) {
    // Called exclusively by the worker owning Session. It cannot Finish
    // concurrently with itself. Audio producers never touch heap samples.
    auto* p=storage;
    if(!p || at_us<p->start_us || at_us-p->start_us>=kBins*kBinUs) return;
    if(p->last_sample_us>=0 && at_us-p->last_sample_us<100000) return;
    const auto bin=static_cast<unsigned>((at_us-p->start_us)/kBinUs);
    auto& m=p->heap[bin/kSampleStride];
    if(m.bin_plus_one) return;
    p->last_sample_us=at_us;
    const auto started=esp_timer_get_time();
    constexpr uint32_t internal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
    constexpr uint32_t dma=MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA;
    m.internal=heap_caps_get_free_size(internal);
    m.largest=heap_caps_get_largest_free_block(internal);
    m.dma=heap_caps_get_free_size(dma);
    m.dma_largest=heap_caps_get_largest_free_block(dma);
    m.bin_plus_one=bin+1;
    ++p->samples;
    p->sample_us+=static_cast<uint64_t>(esp_timer_get_time()-started);
}
bool Active() { return active.load(std::memory_order_acquire); }
void RecordEvent(unsigned kind, int64_t start, int64_t end, size_t bytes, int error, int state) {
    if(kind>=kKinds || !Active()) return;
    portENTER_CRITICAL(&mux);
    if(storage) AddSpan(*storage,kind,start,end,bytes,error,state);
    portEXIT_CRITICAL(&mux);
}
} // namespace stackchan::contention

extern "C" bool stackchan_contention_active() {
    return stackchan::contention::Active();
}
extern "C" void stackchan_contention_record(unsigned kind, int64_t start_us,
    int64_t end_us, size_t bytes, int error, int state) {
    stackchan::contention::RecordEvent(kind,start_us,end_us,bytes,error,state);
}
