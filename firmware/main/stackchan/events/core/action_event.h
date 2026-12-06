#pragma once
#include "event_manager.h"

namespace stackchan::events {
// A controller executes on its existing serialized owner (e.g. LVGL).
// Start is synchronous; its stack arguments never survive dispatch. Only
// the stable controller pointer and its idempotent cleanup survive admission.
class ActionEvent : public EventBase {
public:
    using Manager = EventManager<kEventCapacity>;
    using UpdateHandler = Result (*)(void*, const Context&);
    using StopHandler = bool (*)(void*, const Context&, Result);
    constexpr explicit ActionEvent(Descriptor descriptor) : descriptor_(descriptor) {}
    Descriptor Describe() const override { return descriptor_; }
    bool CanStart(const Context&) const override { return start_ != nullptr; }
    Result OnStart(const Context& context) override {
        outcome_ = start_(payload_, context);
        return outcome_;
    }
    Result OnUpdate(const Context& context) override { return update_ ? update_(owner_, context) : Result::Running; }
    bool OnStop(const Context& context, Result result) override {
        if (stop_ && !stop_(owner_, context, result)) return false;
        owner_ = nullptr;
        stop_ = nullptr;
        update_ = nullptr;
        return true;
    }
    template<class Start>
    bool Offer(Manager& manager, uint32_t now, Start start, Token* active = nullptr,
               void* owner = nullptr, StopHandler stop = nullptr,
               Token parent = {}, Dependency dependency = Dependency::AfterSuccess,
               UpdateHandler update = nullptr, ResourceMask extra_required = 0) {
        if (manager.Status(descriptor_.type) != State::Idle) return false;
        if (active) *active = {};
        owner_ = owner;
        stop_ = stop;
        update_ = update;
        outcome_ = Result::Skipped;
        payload_ = &start;
        start_ = [](void* p, const Context& ctx) { return (*static_cast<Start*>(p))(ctx); };
        auto token = manager.Request(descriptor_.type, now, parent, dependency, extra_required);
        if (token) manager.Dispatch(now);
        start_ = nullptr;
        payload_ = nullptr;
        if (token && manager.Status(descriptor_.type) == State::Pending) manager.Cancel(token, now);
        if (manager.Status(descriptor_.type) == State::Idle) {
            owner_ = nullptr;
            stop_ = nullptr;
            update_ = nullptr;
        }
        if (outcome_ != Result::Running && outcome_ != Result::Completed) return false;
        if (outcome_ == Result::Running) {
            if (!manager.IsRunning(token)) return false;
            if (active) *active = token;
        }
        return true;
    }
private:
    Descriptor descriptor_;
    void* payload_ = nullptr;
    Result (*start_)(void*, const Context&) = nullptr;
    void* owner_ = nullptr;
    StopHandler stop_ = nullptr;
    UpdateHandler update_ = nullptr;
    Result outcome_ = Result::Skipped;
};
} // namespace stackchan::events
