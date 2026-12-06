#include "hal/board/wake_doa_job.h"
#include <atomic>
#include <cassert>
#include <cstdlib>
#include <thread>

using stackchan::stage1::WakeDoaJob;
namespace {
std::atomic<int> calls{0}, freed{0};
std::atomic<bool> release{false};
std::thread worker;
void Free(void* p) { ++freed; std::free(p); }
WakeDoaJob::Snapshot Pcm() {
    return WakeDoaJob::Snapshot(static_cast<int16_t*>(std::malloc(sizeof(int16_t)*2)), Free);
}
int Analyze(const int16_t* pcm, size_t frames) {
    assert(pcm && frames == 1);
    ++calls;
    while (!release.load()) std::this_thread::yield();
    return -413;
}
void Yield() { std::this_thread::yield(); }
bool Launch(WakeDoaJob* job) {
    worker = std::thread([job] { job->Run(); });
    return true;
}
bool Fail(WakeDoaJob*) { return false; }
}
int main() {
    // The camera worker can continue without waiting for the DOA result.
    {
        WakeDoaJob job(Pcm(), 1, Analyze, Yield);
        job.Start(Launch);
        while (!calls.load()) Yield();
        job.Start(Launch); // one request only
        assert(!job.Ready());
        job.DiscardUnstarted(); // visible person does not wait for the running task
        assert(!job.Ready());
        release = true;
        while (!job.Ready()) Yield();
        assert(job.YawDelta() == -413);
    }
    worker.join();
    assert(calls == 1 && freed == 1);
    // Failed task creation: preserve on-demand analysis for empty views.
    {
        WakeDoaJob job(Pcm(), 1, Analyze, Yield);
        job.Start(Fail);
        assert(!job.Ready());
        job.ResolveFallback();
        job.ResolveFallback();
        assert(job.Ready() && job.YawDelta() == -413);
    }
    assert(calls == 2 && freed == 2);
    // Visible person, task allocation failed: no unnecessary synchronous DOA.
    {
        WakeDoaJob job(Pcm(), 1, Analyze, Yield);
        job.Start(Fail);
        job.DiscardUnstarted();
        job.ResolveFallback();
        assert(job.Ready() && job.YawDelta() == 0);
    }
    assert(calls == 2 && freed == 3);
    {
        WakeDoaJob job(WakeDoaJob::Snapshot(nullptr, Free), 0, Analyze, Yield);
        job.Start(Launch);
        assert(job.Ready() && job.YawDelta() == 0);
    }
    // End of conversation must not destroy the in-flight task context.
    release = false;
    std::thread finisher;
    {
        WakeDoaJob job(Pcm(), 1, Analyze, Yield);
        job.Start(Launch);
        while (calls != 3) Yield();
        finisher = std::thread([] { release = true; });
    }
    finisher.join();
    worker.join();
    assert(calls == 3 && freed == 4);
}
