#pragma once
#include <algorithm>
#include <cstdint>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace stackchan::perception {
// Owned by the perception worker; one timer/semaphore reused across frames.
// The callback owns no worker pointer or task-notification index.
class RetryWait {
public:
    RetryWait() = default;
    RetryWait(const RetryWait&) = delete;
    RetryWait& operator=(const RetryWait&) = delete;
    ~RetryWait() {
        if (timer_) {
            // The callback may still be giving the semaphore on another core.
            // Never free its argument until the callback is fully quiescent.
            const auto stopped = esp_timer_stop_blocking(timer_, portMAX_DELAY);
            if (stopped != ESP_OK) {
                ESP_LOGW(kTag, "retry timer stop failed: %d; retaining callback resources", stopped);
                return;
            }
            const auto deleted = esp_timer_delete(timer_);
            if (deleted != ESP_OK) {
                ESP_LOGW(kTag, "retry timer delete failed: %d; retaining callback resources", deleted);
                return;
            }
        }
        if (ready_) vSemaphoreDelete(ready_);
    }

    void WaitUntil(int64_t deadline_us, int64_t requested_us = kRetryUs) {
        if (requested_us <= 0) return;
        if (esp_timer_get_time() >= deadline_us) return;
        if (!disabled_ && !timer_) Init();
        const auto remaining_us = deadline_us - esp_timer_get_time();
        if (remaining_us <= 0) return;
        if (!disabled_) {
            const auto delay_us = std::min(requested_us, remaining_us);
            const auto started = esp_timer_start_once(timer_, static_cast<uint64_t>(delay_us));
            if (started == ESP_OK) {
                // The semaphore wakes the worker independently of the RTOS tick.
                // Two ticks are a watchdog only, not the normal retry interval.
                if (xSemaphoreTake(ready_, 2) == pdTRUE) return;
                // Do not rearm after a timeout: a late callback could otherwise
                // satisfy a subsequent wait. The watchdog already yielded CPU.
                Disable("timeout", ESP_ERR_TIMEOUT);
                return;
            }
            Disable("start", started);
        }
        if (esp_timer_get_time() < deadline_us) vTaskDelay(1);
    }

private:
    static constexpr char kTag[] = "PerceptionRetry";
    static constexpr int64_t kRetryUs = 1000;
    static void Wake(void* arg) {
        xSemaphoreGive(static_cast<SemaphoreHandle_t>(arg));
    }
    void Disable(const char* reason, esp_err_t error) {
        disabled_ = true;
        ESP_LOGW(kTag, "[TRACK_STREAM] retry_wait=fallback reason=%s error=%d", reason, error);
    }
    void Init() {
        ready_ = xSemaphoreCreateBinary();
        if (!ready_) {
            Disable("semaphore", ESP_ERR_NO_MEM);
            return;
        }
        esp_timer_create_args_t args{};
        args.callback = Wake;
        args.arg = ready_;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "perception_retry";
        esp_timer_handle_t timer = nullptr;
        const auto result = esp_timer_create(&args, &timer);
        if (result != ESP_OK) {
            vSemaphoreDelete(ready_);
            ready_ = nullptr;
            Disable("create", result);
            return;
        }
        timer_ = timer;
    }
    esp_timer_handle_t timer_ = nullptr;
    SemaphoreHandle_t ready_ = nullptr;
    bool disabled_ = false;
};
} // namespace stackchan::perception
