#pragma once
#include <atomic>
#include <mutex>
#include <type_traits>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

namespace stackchan::motion::executor {

// Exactly one synchronous request in flight. The caller owns its callable
// until completion; the worker never takes the submit mutex or a UI lock.
struct Request {
    void (*run)(void*);
    void* context;
};
inline std::atomic<TaskHandle_t> owner{nullptr};
inline std::atomic<Request*> pending{nullptr};
inline std::mutex submit_mutex;
inline StaticSemaphore_t done_storage;
inline SemaphoreHandle_t done = nullptr;

inline bool external() {
    const auto task = owner.load(std::memory_order_acquire);
    return task && task != xTaskGetCurrentTaskHandle();
}
template<class F>
void invoke(F&& fn) {
    if (!external()) { fn(); return; }
    std::lock_guard<std::mutex> lock(submit_mutex);
    const auto task = owner.load(std::memory_order_acquire);
    if (!task) { fn(); return; }
    using Callable = std::remove_reference_t<F>;
    Request request{[](void* p) { (*static_cast<Callable*>(p))(); }, &fn};
    pending.store(&request, std::memory_order_release);
    xTaskNotifyGive(task);
    // Never abandon a stack-backed request while it is in flight.
    xSemaphoreTake(done, portMAX_DELAY);
}
inline void service() {
    if (auto* request = pending.exchange(nullptr, std::memory_order_acq_rel)) {
        request->run(request->context);
        xSemaphoreGive(done);
    }
}
} // namespace stackchan::motion::executor
