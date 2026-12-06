#pragma once
#include "../events/core/event_base.h"
#include <array>
#include <atomic>
#include <mutex>
namespace stackchan::events {
class ResourceManager {
public:
    Token NewToken(Type type) {
        auto id = generation_.fetch_add(1) + 1;
        if (!id) id = generation_.fetch_add(1) + 1;
        return {type, id};
    }
    bool CanAcquire(Token token, ResourceMask mask) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return CanAcquireLocked(token, mask);
    }
    bool Acquire(Token token, ResourceMask mask) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!CanAcquireLocked(token, mask)) return false;
        for (size_t i = 0; i < owners_.size(); ++i)
            if (mask & (ResourceMask(1) << i)) owners_[i] = token;
        return true;
    }
private:
    bool CanAcquireLocked(Token token, ResourceMask mask) const {
        if (!token || !ValidResources(mask)) return false;
        for (size_t i = 0; i < owners_.size(); ++i)
            if ((mask & (ResourceMask(1) << i)) && owners_[i] && owners_[i] != token) return false;
        return true;
    }
public:
    bool Available(ResourceMask mask) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!ValidResources(mask)) return false;
        for (size_t i = 0; i < owners_.size(); ++i)
            if ((mask & (ResourceMask(1) << i)) && owners_[i]) return false;
        return true;
    }
    void Release(Token token, ResourceMask mask = kAllResources) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!token) return;
        for (size_t i = 0; i < owners_.size(); ++i)
            if ((mask & (ResourceMask(1) << i)) && owners_[i] == token) owners_[i] = {};
    }
    std::array<Token, kResourceCount> Owners() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return owners_;
    }
    ResourceMask Held(Token token) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ResourceMask mask = 0;
        if (token) for (size_t i = 0; i < owners_.size(); ++i)
            if (owners_[i] == token) mask |= ResourceMask(1) << i;
        return mask;
    }
private:
    mutable std::mutex mutex_;
    std::atomic<uint32_t> generation_{0};
    std::array<Token, kResourceCount> owners_{};
};

// Move-only RAII lease. Normal event completion explicitly resets this
// only after OnStop acknowledges all asynchronous cleanup.
class ResourceLease {
public:
    ResourceLease() = default;
    ResourceLease(const ResourceLease&) = delete;
    ResourceLease& operator=(const ResourceLease&) = delete;
    ResourceLease(ResourceLease&& other) noexcept { Take(other); }
    ResourceLease& operator=(ResourceLease&& other) noexcept {
        if (this != &other) { Reset(); Take(other); }
        return *this;
    }
    ~ResourceLease() { Reset(); }
    bool Acquire(ResourceManager& manager, Token token, ResourceMask mask) {
        if (manager_ && (manager_ != &manager || token_ != token)) return false;
        if (!manager.Acquire(token, mask)) return false;
        manager_ = &manager;
        token_ = token;
        return true;
    }
    bool Add(ResourceMask mask) {
        return manager_ && manager_->Acquire(token_, mask);
    }
    void Release(ResourceMask mask) {
        if (manager_) manager_->Release(token_, mask);
    }
    void Reset() {
        if (manager_) manager_->Release(token_);
        manager_ = nullptr;
        token_ = {};
    }
private:
    void Take(ResourceLease& other) {
        manager_ = other.manager_; token_ = other.token_;
        other.manager_ = nullptr; other.token_ = {};
    }
    ResourceManager* manager_ = nullptr;
    Token token_{};
};

// Service operations are not new scheduled event types. They use the same
// ledger for synchronous hardware transactions without consuming event slots.
enum class ServiceOwner : Type {
    Camera = 0x8000, Storage = 0x8001, SubtitlePresentation = 0x8002,
    ExpressionPresentation = 0x8003, LightingPresentation = 0x8004
};
inline bool AcquireServiceLease(ResourceManager& manager, ResourceLease& lease,
                                ServiceOwner owner, ResourceMask mask) {
    return lease.Acquire(manager, manager.NewToken(static_cast<Type>(owner)), mask);
}
} // namespace stackchan::events
