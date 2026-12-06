#pragma once
#include "../presentation_lease.h"

namespace stackchan::stage1 {
// The display controller is the sole physical writer of the caption resource.
// A caption may remain visible after the audio event has returned its lease.
// All methods run under the existing LVGL serialization, not on the audio task.
class CaptionPresentation {
public:
    static constexpr auto kResource = events::Mask(events::Resource::Subtitle);
    template<class Manager>
    bool Reserve(Manager& manager) {
        return lease_.Acquire(manager);
    }
    template<class Manager>
    bool Show(Manager& manager) {
        if (!Reserve(manager)) return false;
        revision_ = NextRevision();
        visible_ = true;
        return true;
    }
    void Hide() {
        if (visible_) revision_ = NextRevision();
        visible_ = false;
        ReleaseReservation();
    }
    void ReleaseReservation() {
        if (visible_) return;
        lease_.Release();
    }
    bool Visible() const { return visible_; }
    bool Matches(uint32_t revision) const { return revision && visible_ && revision_ == revision; }
    uint32_t Revision() const { return revision_; }
private:
    static uint32_t NextRevision() {
        auto revision = next_revision_.fetch_add(1) + 1;
        if (!revision) revision = next_revision_.fetch_add(1) + 1;
        return revision;
    }
    inline static std::atomic<uint32_t> next_revision_{0};
    PresentationLease lease_{events::ServiceOwner::SubtitlePresentation, kResource};
    uint32_t revision_ = 0;
    bool visible_ = false;
};
} // namespace stackchan::stage1
