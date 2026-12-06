#pragma once
#include "../events/core/event_manager.h"

namespace stackchan::stage1 {
// The existing serialized UI controller owns presentation through the actual
// visual cleanup, rather than through the earlier audio completion callback.
class PresentationLease {
public:
    PresentationLease(events::ServiceOwner owner, events::ResourceMask mask) : owner_(owner), mask_(mask) {}
    template<class Manager>
    bool Acquire(Manager& manager) {
        if (held_) return true;
        held_ = manager.AcquireService(lease_, owner_, mask_);
        return held_;
    }
    void Release() { lease_.Reset(); held_ = false; }
    bool Held() const { return held_; }
private:
    events::ServiceOwner owner_;
    events::ResourceMask mask_;
    events::ResourceLease lease_;
    bool held_ = false;
};
} // namespace stackchan::stage1
