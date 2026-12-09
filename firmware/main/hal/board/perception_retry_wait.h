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
    enum class Result { Timer, Tick, Skipped, Timeout };
    RetryWait() = default;
    RetryWait(const RetryWait&) = delete;
    RetryWait& operator=(const RetryWait&) = delete;
    ~RetryWait() {
        if (timer_) {
            // Never free the callback argument until it is fully quiescent.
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

    // Recovery is bounded and attempted only between frames, not on every
    // packet. Zero ticks means never wait for a stalled timer callback here.
    void BeginFrame() {
        if (!recovering_ || esp_timer_get_time() < recover_after_us_) return;
        if (timer_) {
            const auto stopped = esp_timer_stop_blocking(timer_, 0);
            if (stopped != ESP_OK) {
                Fault("stop", stopped);
                return;
            }
            // An expired callback may have given this token after the watchdog
            // timed out. Drain only AFTER stop has guaranteed quiescence.
            xSemaphoreTake(ready_, 0);
        } else if (!Init()) {
            return;
        }
        recovering_ = false;
        probe_ = true;
    }

    Result WaitUntil(int64_t deadline_us, int64_t requested_us=kRetryUs) {
        return Wait(deadline_us, requested_us, true);
    }
    Result PaceUntil(int64_t deadline_us, int64_t requested_us) {
        return Wait(deadline_us, requested_us, false);
    }

private:
    static constexpr char kTag[] = "PerceptionRetry";
    static constexpr int64_t kRetryUs = 1000;
    static constexpr int64_t kRecoveryUs = 1000000;
    static void Wake(void* arg) {
        xSemaphoreGive(static_cast<SemaphoreHandle_t>(arg));
    }
    void Fault(const char* reason, esp_err_t error) {
        recovering_ = true;
        probe_ = false;
        recover_after_us_ = esp_timer_get_time() + kRecoveryUs;
        ESP_LOGW(kTag, "[TRACK_STREAM] retry_wait=fallback reason=%s error=%d", reason, error);
    }
    Result Fallback(int64_t deadline_us, bool retry) {
        // Keep the legacy tick backoff for an actual local send failure only.
        // Applying it to every planned burst gap would exceed the frame budget.
        if (!retry || esp_timer_get_time() >= deadline_us) return Result::Skipped;
        vTaskDelay(1);
        return Result::Tick;
    }
    Result Wait(int64_t deadline_us, int64_t requested_us, bool retry) {
        if (requested_us <= 0 || esp_timer_get_time() >= deadline_us) return Result::Skipped;
        if (recovering_) return Fallback(deadline_us, retry);
        if (!timer_ && !Init()) return Fallback(deadline_us, retry);
        const auto remaining_us = deadline_us - esp_timer_get_time();
        if (remaining_us <= 0) return Result::Skipped;
        const auto delay_us = std::min(requested_us, remaining_us);
        const auto started = esp_timer_start_once(timer_, static_cast<uint64_t>(delay_us));
        if (started != ESP_OK) {
            Fault("start", started);
            return Fallback(deadline_us, retry);
        }
        // Two ticks are a watchdog only, not the normal retry/pace interval.
        if (xSemaphoreTake(ready_, 2) != pdTRUE) {
            // Already yielded CPU. Do not add a tick or rearm an unsafe timer.
            Fault("timeout", ESP_ERR_TIMEOUT);
            return Result::Timeout;
        }
        if (probe_) {
            probe_ = false;
            ESP_LOGI(kTag, "[TRACK_STREAM] retry_wait=recovered");
        }
        return Result::Timer;
    }
    bool Init() {
        ready_ = xSemaphoreCreateBinary();
        if (!ready_) {
            Fault("semaphore", ESP_ERR_NO_MEM);
            return false;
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
            Fault("create", result);
            return false;
        }
        timer_ = timer;
        return true;
    }
    esp_timer_handle_t timer_ = nullptr;
    SemaphoreHandle_t ready_ = nullptr;
    int64_t recover_after_us_ = 0;
    bool recovering_ = false;
    bool probe_ = false;
};
} // namespace stackchan::perception
