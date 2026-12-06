#pragma once
#include "event_registry.h"
#include "event_scheduler.h"

namespace stackchan::events {
// One owner task. Workers must publish intents through their existing mailbox;
// they may not enter event callbacks. No allocation, worker, or lock here.
// A registered object must outlive its registration (including async cleanup).
// Callbacks may not re-enter the manager; submit dependent work after Tick.
template<size_t Capacity> class EventManager {
public:
    using Observer = void (*)(Token, State, Result);
    using LifecycleObserver = void (*)(const LifecycleRecord&);
    explicit EventManager(Observer observer = nullptr, LifecycleObserver lifecycle_observer = nullptr)
        : external_(resources_, lifecycle_observer), observer_(observer), lifecycle_observer_(lifecycle_observer) {}
    EventManager(const EventManager&) = delete;
    EventManager& operator=(const EventManager&) = delete;

    bool Register(EventBase& event) { return registry_.Register(event); }
    bool RegisterExternal(Descriptor descriptor, bool accepts_children = false) { return external_.Register(descriptor, accepts_children); }
    ExternalEventRegistry& External() { return external_; }
    const ExternalEventRegistry& External() const { return external_; }
    // Disable/remove cancels pending work, but never abandons a live owner.
    bool Unregister(Type type, uint32_t now) {
        auto* slot = Find(type);
        if (!slot) return true;
        slot->retiring = true;
        if (slot->state != State::Idle) Cancel(slot->token, now);
        if (slot->state != State::Idle) return false;
        registry_.Erase(*slot);
        return true;
    }
    bool SetEnabled(Type type, bool enabled, uint32_t now) {
        auto* slot = Find(type);
        if (!slot || slot->retiring) return false;
        slot->enabled = enabled;
        if (!enabled && slot->state != State::Idle) Stop(*slot, now, Result::Canceled);
        return true;
    }
    Token Request(Type type, uint32_t now, Token parent = {}, Dependency dependency = Dependency::AfterSuccess,
                  ResourceMask extra_required = 0) {
        auto* slot = Find(type);
        if (!slot || !slot->enabled || slot->retiring || slot->state != State::Idle) return {};
        if (!ValidResources(extra_required) || (dependency == Dependency::Concurrent && !parent)) return {};
        const Token log_parent = parent;
        const bool external_parent = parent && dependency == Dependency::Concurrent && external_.CanAttach(parent);
        if (parent && !external_parent) {
            const auto* p = Find(parent.type);
            if (!p || p == slot) return {};
            if (dependency == Dependency::Concurrent && (p->token != parent || p->state == State::Idle || p->state == State::Stopping)) return {};
            if (p->token != parent || p->state == State::Idle) {
                if (p->last != parent || p->last_result != Result::Completed) return {};
                parent = {};
            } else {
                // A live dependency must not introduce an ancestor cycle.
                for (auto* ancestor = p; ancestor && ancestor->dependency.parent;) {
                    ancestor = Find(ancestor->dependency.parent.type);
                    if (ancestor == slot) return {};
                }
            }
        }
        slot->token = resources_.NewToken(type);
        slot->dependency = {parent, dependency};
        slot->external_parent = external_parent;
        slot->required = slot->desc.resources | extra_required;
        slot->acquired = 0;
        slot->since = slot->requested_at = now;
        slot->started = false;
        slot->started_at = 0;
        slot->log_parent = log_parent;
        slot->state = State::Pending;
        Notify(*slot, now, Result::Running);
        return slot->token;
    }
    bool Cancel(Token token, uint32_t now) {
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->state == State::Idle) return false;
        Stop(*slot, now, Result::Canceled);
        return true;
    }
    void CancelAll(uint32_t now) {
        for (auto& slot : registry_.slots_) if (slot.state != State::Idle) Stop(slot, now, Result::Canceled);
    }
    State Status(Type type) const {
        const auto* slot = Find(type);
        return slot ? slot->state : State::Idle;
    }
    bool IsRunning(Token token) const {
        const auto* slot = Find(token.type);
        return token && ((slot && slot->token == token && slot->state == State::Running && DependencyReady(*slot)) || external_.Active(token));
    }
    Result LastResult(Token token) const {
        const auto* slot = Find(token.type);
        return slot && slot->last == token ? slot->last_result : Result::Running;
    }
    const ResourceManager& Resources() const { return resources_; }
    // Safe on a service worker: accesses only the locked resource ledger,
    // never the UI event registry or its callbacks.
    bool AcquireService(ResourceLease& lease, ServiceOwner owner, ResourceMask mask) {
        return AcquireServiceLease(resources_, lease, owner, mask);
    }
    // Physical audio completion may precede the next LVGL update. The
    // exact owner can relinquish those resources without calling UI code.
    void ReleaseCompletedExternalResources(Token token, ResourceMask mask) { resources_.Release(token, mask); }
    bool ResourcesAvailable(ResourceMask mask) const { return resources_.Available(mask); }

    // Optional resources are acquired by the same live event, not by an
    // independent owner. A stale token cannot release or extend a new lease.
    bool AcquireOptional(Token token, ResourceMask mask) {
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->state != State::Running || !DependencyReady(*slot)) return false;
        const auto acquire = [&] { return slot->lease.Add(mask); };
        if (!(slot->external_parent ? external_.WithAttachableParent(slot->dependency.parent, acquire) : acquire())) return false;
        slot->acquired |= mask;
        return true;
    }
    bool ReleaseOptional(Token token, ResourceMask mask) {
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->state != State::Running ||
            !ValidResources(mask) || (mask & slot->required)) return false;
        slot->lease.Release(mask);
        return true;
    }
    // A controller can acknowledge a resource's own physical cleanup while
    // another axis/resource is still stopping. The token must be stopping;
    // the old event can never take the released resource back or release it
    // from a newer owner. Normal required resources cannot be dropped while running.
    bool ReleaseStoppedResources(Token token, ResourceMask mask) {
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->state != State::Stopping || !ValidResources(mask)) return false;
        slot->lease.Release(mask);
        return true;
    }
    // Existing controllers may report exact completion after their own work
    // point instead of adding a polling state machine to the common manager.
    bool Complete(Token token, uint32_t now, Result result = Result::Completed) {
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->state != State::Running ||
            result == Result::Running) return false;
        Stop(*slot, now, result);
        return true;
    }

    // Always service active cleanup and deadlines, even when a higher-level
    // scene exits early. Admission may be deferred to the normal policy point.
    void Service(uint32_t now) {
        for (auto& slot : registry_.slots_) {
            if (slot.state != State::Idle && slot.external_parent &&
                !external_.Active(slot.dependency.parent))
                Stop(slot, now, Result::Canceled);
            if (slot.state == State::Pending && EventScheduler::Expired(now, slot.since, slot.desc.pending_ms))
                Stop(slot, now, Result::TimedOut);
            else if (slot.state == State::Running) {
                if (EventScheduler::Expired(now, slot.since, slot.desc.running_ms)) Stop(slot, now, Result::TimedOut);
                else {
                    const auto result = slot.event->OnUpdate({now, slot.token});
                    if (result != Result::Running) Stop(slot, now, result);
                }
            } else if (slot.state == State::Stopping) PollStop(slot, now);
        }
        ServiceExternalCleanup(now);
    }
    // Screen teardown has already canceled running events under the UI lock.
    // Later update ticks may acknowledge physical cleanup even without an
    // avatar. Do not dispatch or update an ordinary running event here.
    void ServiceCleanup(uint32_t now) {
        for (auto& slot : registry_.slots_)
            if (slot.state == State::Stopping) PollStop(slot, now);
        ServiceExternalCleanup(now);
    }
    void Dispatch(uint32_t now) {
        // At most one admission attempt per registered type per dispatch.
        // Stable registration order breaks equal-priority ties.
        std::array<bool, Capacity> visited{};
        for (size_t n = 0; n < Capacity; ++n) {
            size_t best = Capacity;
            for (size_t i = 0; i < Capacity; ++i) {
                const auto& slot = registry_.slots_[i];
                if (!visited[i] && slot.state == State::Pending && DependencyReady(slot) &&
                    (best == Capacity || slot.desc.priority > registry_.slots_[best].desc.priority)) best = i;
            }
            if (best == Capacity) break;
            visited[best] = true;
            auto& slot = registry_.slots_[best];
            if (EventScheduler::Expired(now, slot.since, slot.desc.pending_ms)) {
                Stop(slot, now, Result::TimedOut);
                continue;
            }
            if (!slot.event->CanStart({now, slot.token})) continue;
            if (!AcquireForStart(slot)) {
                if (slot.desc.may_preempt && CanPreemptConflicts(slot)) {
                    for (auto& other : registry_.slots_) if (other.state == State::Running &&
                        (resources_.Held(other.token) & slot.required))
                        Stop(other, now, Result::Canceled);
                }
                // Stopping an owner can also terminate its dependent events.
                // Never admit a request that was canceled during that cleanup.
                if (slot.state != State::Pending || !DependencyReady(slot) ||
                    !AcquireForStart(slot)) continue;
            }
            // A foreign parent can finish while admission is acquiring the
            // resource ledger. Recheck before invoking the controller; any
            // child admitted before this check is still serviced until cleanup.
            if (slot.external_parent && !external_.CanAttach(slot.dependency.parent)) {
                Stop(slot, now, Result::Canceled);
                continue;
            }
            slot.acquired |= slot.required;
            slot.since = slot.started_at = now;
            slot.started = true;
            slot.state = State::Running;
            Notify(slot, now, Result::Running);
            // Logging can itself take time; an ending foreign parent must
            // not launch a controller that has not actually started yet.
            if (slot.external_parent && !external_.CanAttach(slot.dependency.parent)) {
                // Running was already published: pair that admission
                // record with a terminal record even though OnStart is skipped.
                Finish(slot, now, Result::Canceled);
                continue;
            }
            const auto result = slot.event->OnStart({now, slot.token});
            if (slot.external_parent && !external_.Active(slot.dependency.parent))
                Stop(slot, now, Result::Canceled);
            else if (result != Result::Running) Stop(slot, now, result);
        }
    }
    void Tick(uint32_t now) { Service(now); Dispatch(now); }
private:
    using Slot = typename EventRegistry<Capacity>::Slot;
    Slot* Find(Type type) { return registry_.Find(type); }
    const Slot* Find(Type type) const { return registry_.Find(type); }
    void ServiceExternalCleanup(uint32_t now) {
        external_.Service(now, [&](Token parent) {
            for (const auto& slot : registry_.slots_)
                if (slot.state != State::Idle && slot.dependency.parent == parent) return true;
            return false;
        });
    }
    bool AcquireForStart(Slot& slot) {
        const auto acquire = [&] { return slot.lease.Acquire(resources_, slot.token, slot.required); };
        return slot.external_parent ? external_.WithAttachableParent(slot.dependency.parent, acquire) : acquire();
    }
    bool DependencyReady(const Slot& slot) const {
        if (!slot.dependency.parent) return true;
        if (!slot.dependency.Concurrent()) return false;
        if (slot.external_parent) return external_.CanAttach(slot.dependency.parent);
        const auto* parent = Find(slot.dependency.parent.type);
        return parent && parent->token == slot.dependency.parent && parent->state == State::Running;
    }
    bool IsAncestor(Token ancestor, const Slot& slot) const {
        Token parent = slot.dependency.parent;
        while (parent) {
            if (parent == ancestor) return true;
            const auto* next = Find(parent.type);
            if (!next || next->token != parent || next->state == State::Idle) break;
            parent = next->dependency.parent;
        }
        return false;
    }
    bool CanPreemptConflicts(const Slot& requester) const {
        // All-or-nothing preflight: do not interrupt one owner if another
        // noninterruptible owner would still prevent the requested admission.
        const auto owners = resources_.Owners();
        for (size_t i = 0; i < owners.size(); ++i) {
            const Token token = owners[i];
            if (!token || token == requester.token || !(requester.required & (ResourceMask{1} << i))) continue;
            const auto* owner = Find(token.type);
            // External audio and synchronous service owners are not subject
            // to UI-side preemption. Do not cancel any other owner either.
            if (!owner || owner->token != token || owner->state != State::Running ||
                !owner->desc.preemptible || owner->desc.priority >= requester.desc.priority ||
                IsAncestor(owner->token, requester)) return false;
        }
        return true;
    }
    void Notify(const Slot& slot, uint32_t now, Result result) const {
        if (observer_) observer_(slot.token, slot.state, result);
        if (lifecycle_observer_) lifecycle_observer_({slot.token, slot.log_parent, slot.state, result, now, slot.requested_at, slot.started_at, slot.started, slot.acquired, resources_.Held(slot.token)});
    }
    void Stop(Slot& slot, uint32_t now, Result result) {
        if (slot.state == State::Stopping || slot.state == State::Idle) return;
        if (slot.state == State::Pending) { Finish(slot, now, result); return; }
        slot.stopping_result = result;
        slot.state = State::Stopping;
        slot.stop_acknowledged = false;
        Notify(slot, now, result);
        for (auto& child : registry_.slots_) if (child.dependency.parent == slot.token && child.dependency.Concurrent() && child.state != State::Idle)
            Stop(child, now, Result::Canceled);
        PollStop(slot, now);
    }
    void PollStop(Slot& slot, uint32_t now) {
        if (!slot.stop_acknowledged)
            slot.stop_acknowledged = slot.event->OnStop({now, slot.token}, slot.stopping_result);
        if (!slot.stop_acknowledged) return;
        for (const auto& child : registry_.slots_) if (child.dependency.parent == slot.token && child.dependency.Concurrent() && child.state != State::Idle) return;
        Finish(slot, now, slot.stopping_result);
    }
    void Finish(Slot& slot, uint32_t now, Result result) {
        const Token token = slot.token;
        slot.lease.Reset();
        slot.last = token;
        slot.last_result = result;
        slot.state = State::Idle;
        slot.dependency.parent = {};
        Notify(slot, now, result);
        // Resolve children now, before the parent's slot can be reused.
        for (auto& child : registry_.slots_) if (child.state == State::Pending && child.dependency.parent == token) {
            child.dependency.parent = {};
            if (result != Result::Completed || child.dependency.Concurrent()) Finish(child, now, Result::Skipped);
        }
    }
    // The registry's leases must be destroyed before their resource manager.
    ResourceManager resources_;
    ExternalEventRegistry external_;
    EventRegistry<Capacity> registry_;
    Observer observer_;
    LifecycleObserver lifecycle_observer_;
};
} // namespace stackchan::events
