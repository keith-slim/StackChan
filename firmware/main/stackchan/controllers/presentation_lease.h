#pragma once
#include "../events/core/event_manager.h"
#include "../port_stage1/speech_face_policy.h"

namespace stackchan::stage1 {
// Owner-tagged face lease over the shared Expression|Mouth ledger entry.
// Holds are a set, not a refcount: Acquire(who) is idempotent and
// Release(who) clears only that owner's hold; the underlying service
// lease is held while any owner remains. Callers use Acquire as an
// idempotent "make sure I own the face" check without a paired release
// per call (SetEmotion per emotion packet, caption Show per phrase,
// conversation lighting per status), so counting calls strands the
// underlying lease and blocks every later scene. This replaces both
// the anonymous boolean lease (whose unconditional release could drop
// another route's hold) and the per-call refcount (which leaked).
class PresentationLease {
public:
    PresentationLease(events::ServiceOwner owner, events::ResourceMask mask) : owner_(owner), mask_(mask) {}
    template<class Manager>
    bool Acquire(Manager& manager, FaceLeaseOwner who = FaceLeaseOwner::Display) {
        if (holds_[Index(who)]) return true;
        if (!held_) {
            held_ = manager.AcquireService(lease_, owner_, mask_);
            if (!held_) return false; // failed acquire records no hold
        }
        holds_[Index(who)] = true;
        return true;
    }
    void Release(FaceLeaseOwner who = FaceLeaseOwner::Display) {
        holds_[Index(who)] = false;
        if (held_ && !AnyHold()) { lease_.Reset(); held_ = false; }
    }
    void ReleaseAll() {
        for (auto& h : holds_) h = false;
        lease_.Reset();
        held_ = false;
    }
    bool Held() const { return held_; }
    bool HeldBy(FaceLeaseOwner who) const { return holds_[Index(who)]; }
private:
    static size_t Index(FaceLeaseOwner who) { return static_cast<size_t>(who); }
    bool AnyHold() const {
        for (auto h : holds_) if (h) return true;
        return false;
    }
    events::ServiceOwner owner_;
    events::ResourceMask mask_;
    events::ResourceLease lease_;
    bool held_ = false;
    bool holds_[static_cast<size_t>(FaceLeaseOwner::Count)] = {};
};
} // namespace stackchan::stage1
