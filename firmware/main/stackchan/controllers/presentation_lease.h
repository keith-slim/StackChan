#pragma once
#include "../events/core/event_manager.h"
#include "../port_stage1/speech_face_policy.h"

namespace stackchan::stage1 {
// Owner-tagged face lease over the shared Expression|Mouth ledger entry.
// Each caller acquires under its own FaceLeaseOwner and can only release
// its own hold; the underlying service lease is held while any owner
// remains. This replaces the anonymous boolean lease whose unconditional
// release could drop another route's hold (or strand it and block scenes).
class PresentationLease {
public:
    PresentationLease(events::ServiceOwner owner, events::ResourceMask mask) : owner_(owner), mask_(mask) {}
    template<class Manager>
    bool Acquire(Manager& manager, FaceLeaseOwner who = FaceLeaseOwner::Display) {
        if (holds_[Index(who)] > 0) { ++holds_[Index(who)]; return true; }
        if (!held_) {
            held_ = manager.AcquireService(lease_, owner_, mask_);
            if (!held_) return false;
        }
        ++holds_[Index(who)];
        return true;
    }
    void Release(FaceLeaseOwner who = FaceLeaseOwner::Display) {
        if (holds_[Index(who)] > 0) --holds_[Index(who)];
        if (held_ && TotalHolds() == 0) { lease_.Reset(); held_ = false; }
    }
    void ReleaseAll() {
        for (auto& h : holds_) h = 0;
        lease_.Reset();
        held_ = false;
    }
    bool Held() const { return held_; }
    bool HeldBy(FaceLeaseOwner who) const { return holds_[Index(who)] > 0; }
private:
    static size_t Index(FaceLeaseOwner who) { return static_cast<size_t>(who); }
    unsigned TotalHolds() const {
        unsigned total = 0;
        for (auto h : holds_) total += h;
        return total;
    }
    events::ServiceOwner owner_;
    events::ResourceMask mask_;
    events::ResourceLease lease_;
    bool held_ = false;
    uint8_t holds_[static_cast<size_t>(FaceLeaseOwner::Count)] = {};
};
} // namespace stackchan::stage1
