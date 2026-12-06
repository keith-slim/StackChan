#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

namespace stackchan::stage1 {
// One initial DOA request per conversation worker. The owner keeps this
// context alive until the auxiliary task has released its PCM and published
// its result. Only the owner decides whether to move the servos.
class WakeDoaJob {
public:
    using Snapshot = std::unique_ptr<int16_t[], void(*)(void*)>;
    using Analyze = int(*)(const int16_t*, size_t);
    using Launch = bool(*)(WakeDoaJob*);
    using Yield = void(*)();

    WakeDoaJob(Snapshot snapshot, size_t frames, Analyze analyze, Yield yield)
        : snapshot_(std::move(snapshot)), frames_(frames), analyze_(analyze), yield_(yield) {}
    ~WakeDoaJob() {
        while (launched_ && !Ready()) yield_();
    }
    WakeDoaJob(const WakeDoaJob&) = delete;
    WakeDoaJob& operator=(const WakeDoaJob&) = delete;

    void Start(Launch launch) {
        if (attempted_) return;
        attempted_ = true;
        if (!snapshot_) {
            done_.store(true, std::memory_order_release);
            return;
        }
        launched_ = launch(this);
    }
    // Task allocation failure retains the old on-demand DOA path.
    void ResolveFallback() {
        if (attempted_ && !launched_ && !Ready()) Run();
    }
    // A visible person never waits for DOA. If no task was started, free PCM.
    void DiscardUnstarted() {
        if (launched_ || Ready()) return;
        snapshot_.reset();
        done_.store(true, std::memory_order_release);
    }
    bool Ready() const { return done_.load(std::memory_order_acquire); }
    int YawDelta() const { return Ready() ? yaw_delta_ : 0; }
    // Exactly one caller: the successfully launched task or fallback owner.
    void Run() {
        yaw_delta_ = snapshot_ ? analyze_(snapshot_.get(), frames_) : 0;
        snapshot_.reset();
        // Last access to the context by the auxiliary task.
        done_.store(true, std::memory_order_release);
    }
private:
    Snapshot snapshot_;
    size_t frames_;
    Analyze analyze_;
    Yield yield_;
    bool attempted_ = false;
    bool launched_ = false;
    int yaw_delta_ = 0;
    std::atomic<bool> done_{false};
};
} // namespace stackchan::stage1
