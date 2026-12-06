#pragma once
#include "event_base.h"
#include "../../resources/resource_manager.h"

namespace stackchan::events {
class ExternalEventRegistry {
public:
    using Observer = void (*)(const LifecycleRecord&);
    explicit ExternalEventRegistry(ResourceManager& resources, Observer observer) : resources_(resources), observer_(observer) {}
    bool Register(Descriptor desc, bool accepts_children = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!desc.type || !ValidResources(desc.resources) || Find(desc.type)) return false;
        for (auto& slot : slots_) if (!slot.desc.type) { slot.desc = desc; slot.accepts_children = accepts_children; return true; }
        return false;
    }
    Token Begin(Type type, uint32_t now, ResourceMask extra = 0, Token parent = {}) {
        LifecycleRecord record{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto* slot = Find(type);
            if (!slot || slot->token || !ValidResources(extra)) return {};
            if (parent) {
                const auto* p = Find(parent.type);
                if (!p || p->token != parent || p->ending || !p->accepts_children) return {};
            }
            auto token = resources_.NewToken(type);
            if (!resources_.Acquire(token, slot->desc.resources | extra)) return {};
            slot->token = token; slot->parent = parent; slot->at = now; slot->ending = false;
            slot->acquired = slot->desc.resources | extra;
            record = {token, parent, State::Running, Result::Running, now, now, now, true, slot->acquired, slot->acquired};
        }
        if (observer_) observer_(record);
        return record.token;
    }
    bool Acquire(Token token, ResourceMask mask) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto* slot = Find(token.type);
        if (!slot || slot->token != token || slot->ending || !resources_.Acquire(token, mask)) return false;
        slot->acquired |= mask;
        return true;
    }
    Token Current(Type type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto* slot = Find(type);
        return slot && !slot->ending ? slot->token : Token{};
    }
    bool Active(Token token) const { return token && Current(token.type) == token; }
    bool CanAttach(Token parent) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto* slot = Find(parent.type);
        return parent && slot && slot->token == parent && !slot->ending && slot->accepts_children;
    }
    // Serialize the ledger-only part of child admission against parent finish.
    // Never invoke controller callbacks or take hardware locks inside this guard.
    template<class Acquire>
    bool WithAttachableParent(Token parent, Acquire acquire) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto* slot = Find(parent.type);
        return parent && slot && slot->token == parent && !slot->ending &&
               slot->accepts_children && acquire();
    }
    // The owner calls this only after actual audio/worker cleanup. No event
    // callback or hardware lock is taken from a foreign owner task.
    bool Finish(Token token, uint32_t now, Result result) {
        LifecycleRecord record{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto* slot = Find(token.type);
            if (!token || !slot || slot->token != token || slot->ending || result == Result::Running) return false;
            slot->ending = true;
            // The external owner has stopped its own hardware. Retain the
            // parent record until children on other owners have acknowledged.
            resources_.Release(token);
            slot->result = result;
            record = {token, slot->parent, slot->accepts_children ? State::Stopping : State::Idle, result, now, slot->at, slot->at, true, slot->acquired, 0};
            if (!slot->accepts_children) { slot->token = {}; slot->parent = {}; slot->ending = false; }
        }
        if (observer_) observer_(record);
        return true;
    }
    template<class HasInternalChildren>
    void Service(uint32_t now, HasInternalChildren has_internal_children) {
        // Service only from the normal manager owner. A foreign parent that
        // has ended no longer admits child work, including stale callbacks.
        std::array<LifecycleRecord, 6> records{};
        size_t count = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& slot : slots_) {
                if (!slot.token || !slot.ending || has_internal_children(slot.token)) continue;
                bool child = false;
                for (const auto& other : slots_) if (other.token && other.parent == slot.token) { child = true; break; }
                if (child) continue;
                records[count++] = {slot.token, slot.parent, State::Idle, slot.result, now, slot.at, slot.at, true, slot.acquired, 0};
                slot.token = {}; slot.parent = {}; slot.ending = false;
            }
        }
        if (observer_) for (size_t i = 0; i < count; ++i) observer_(records[i]);
    }
private:
    struct Slot { Descriptor desc{}; Token token{}, parent{}; uint32_t at = 0; ResourceMask acquired = 0; bool ending = false, accepts_children = false; Result result = Result::Running; };
    Slot* Find(Type type) { for (auto& slot : slots_) if (slot.desc.type == type) return &slot; return nullptr; }
    const Slot* Find(Type type) const { for (const auto& slot : slots_) if (slot.desc.type == type) return &slot; return nullptr; }
    ResourceManager& resources_;
    Observer observer_;
    mutable std::mutex mutex_;
    std::array<Slot, 6> slots_{};
};

template<size_t Capacity> class EventManager;
template<size_t Capacity> class EventRegistry {
    friend class EventManager<Capacity>;
    struct Slot {
        EventBase* event = nullptr;
        Descriptor desc{};
        State state = State::Idle;
        Token token{}, last{};
        EventDependency dependency{};
        ResourceLease lease;
        ResourceMask required = 0, acquired = 0;
        Result last_result = Result::Running, stopping_result = Result::Running;
        uint32_t since = 0, requested_at = 0, started_at = 0;
        Token log_parent{};
        bool started = false, external_parent = false;
        bool retiring = false, enabled = true;
        bool stop_acknowledged = false;
    };

    bool Register(EventBase& event) {
        const auto d = event.Describe();
        if (!d.type || !ValidResources(d.resources) || Find(d.type)) return false;
        for (auto& slot : slots_) if (!slot.event) {
            slot = {};
            slot.event = &event;
            slot.desc = d;
            return true;
        }
        return false;
    }
    Slot* Find(Type type) {
        for (auto& slot : slots_) if (slot.event && slot.desc.type == type) return &slot;
        return nullptr;
    }
    const Slot* Find(Type type) const {
        for (const auto& slot : slots_) if (slot.event && slot.desc.type == type) return &slot;
        return nullptr;
    }
    void Erase(Slot& slot) { slot = {}; }
    std::array<Slot, Capacity> slots_{};
};
} // namespace stackchan::events
