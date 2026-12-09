#pragma once
#include "stackchan_camera.h"
#include "perception_capture_policy.h"
#include <stackchan/port_stage1/port_stage1.h>
#include <atomic>
#include <algorithm>
#include <utility>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/idf_additions.h>

namespace stackchan::perception_capture {
// A single optional producer slot for the copied-frame fallback. Hardware
// double buffering handles look-ahead directly on the DMA-loan path.
// The consumer never accesses the producer's storage until Ready is published.
class Prefetch {
public:
    Prefetch()=default;
    ~Prefetch() { Close(); }
    Prefetch(const Prefetch&)=delete;
    Prefetch& operator=(const Prefetch&)=delete;
    bool Active() const { return task_ != nullptr; }
    bool Busy() const { return state_.load(std::memory_order_acquire)!=Idle; }
    bool Ready() const { return state_.load(std::memory_order_acquire)==Done; }
    bool Schedule(StackChanCamera& camera,const StackChanCamera::RawFrame& current,
                  uint32_t generation,int64_t queued,int64_t previous_started,
                  int64_t due,const std::atomic<bool>& stop) {
        if(Busy() || disabled_) return false;
        constexpr uint32_t internal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
        constexpr uint32_t external=MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT;
        if(!task_) {
            // Optional PSRAM slot + stack; do not start another task when
            // the internal heap is already under network/audio pressure.
            if(heap_caps_get_free_size(internal)<12*1024 ||
               heap_caps_get_largest_free_block(internal)<4096 ||
               heap_caps_get_free_size(external)<current.size+64*1024 ||
               heap_caps_get_largest_free_block(external)<current.size+16) {
                disabled_=true;
                ESP_LOGI("PerceptionStream","[TRACK_PREFETCH] disabled=memory");
                return false;
            }
            // Allocate the spare before launching the producer. JPEG's
            // output/codec are already open; a failed allocation is benign.
            raw_.data.reset(static_cast<uint8_t*>(heap_caps_aligned_alloc(16,current.size,external)));
            if(!raw_.data) {
                disabled_=true;
                ESP_LOGW("PerceptionStream","[TRACK_PREFETCH] disabled=buffer");
                return false;
            }
            raw_.size=current.size; raw_.width=current.width;
            raw_.height=current.height; raw_.format=current.format;
            closing_.store(false,std::memory_order_release);
            exited_.store(false,std::memory_order_release);
            if(xTaskCreateWithCaps(Entry,"track_capture",8192,this,2,&task_,external)!=pdPASS) {
                task_=nullptr; raw_={}; disabled_=true;
                ESP_LOGW("PerceptionStream","[TRACK_PREFETCH] disabled=task");
                return false;
            }
            ESP_LOGI("PerceptionStream","[TRACK_PREFETCH] enabled=1");
        }
        // After a failed capture the slot may have been released. The
        // serial path can still use its independent buffer; stop prefetching.
        if(!raw_.data || raw_.size!=current.size || raw_.width!=current.width ||
           raw_.height!=current.height) {
            disabled_=true;
            return false;
        }
        camera_=&camera; generation_=generation; queued_=queued;
        previous_started_=previous_started; due_=due; stop_=&stop;
        state_.store(Requested,std::memory_order_release);
        xTaskNotifyGive(task_);
        return true;
    }
    // Always consume the single completed slot, including a canceled job.
    bool Take(StackChanCamera::RawFrame& raw,StackChanCamera::CaptureTiming& timing,
              int64_t& started,bool use) {
        if(!Ready()) return false;
        timing=timing_; started=started_;
        const bool ok=ok_ && use;
        if(ok) std::swap(raw,raw_);
        state_.store(Idle,std::memory_order_release);
        return ok;
    }
    void Close() {
        if(task_) {
            closing_.store(true,std::memory_order_release);
            // The producer owns any in-flight camera lease and must return
            // it before the consumer releases the conversation object.
            while(!exited_.load(std::memory_order_acquire)) vTaskDelay(1);
            task_=nullptr;
        }
        state_.store(Idle,std::memory_order_release);
        raw_={};
        disabled_=false;
    }
private:
    enum State { Idle, Requested, Done };
    std::atomic<State> state_{Idle};
    std::atomic<bool> closing_{false}, exited_{false};
    TaskHandle_t task_=nullptr;
    bool disabled_=false, ok_=false;
    StackChanCamera* camera_=nullptr;
    const std::atomic<bool>* stop_=nullptr;
    uint32_t generation_=0;
    int64_t due_=0,queued_=-1,previous_started_=-1,started_=-1;
    StackChanCamera::RawFrame raw_;
    StackChanCamera::CaptureTiming timing_;
    bool Eligible() const {
        return !closing_.load(std::memory_order_acquire) &&
            !stop_->load(std::memory_order_acquire) &&
            generation_==stackchan::stage1::PerceptionGeneration();
    }
    static void Entry(void* self) {
        static_cast<Prefetch*>(self)->Run();
        vTaskDeleteWithCaps(nullptr);
    }
    void Run() {
        while(!closing_.load(std::memory_order_acquire)) {
            ulTaskNotifyTake(pdTRUE,std::max<TickType_t>(1,pdMS_TO_TICKS(20)));
            if(closing_.load(std::memory_order_acquire)) break;
            if(state_.load(std::memory_order_acquire)!=Requested) continue;
            while(Eligible()) {
                const auto remaining=due_-esp_timer_get_time();
                if(remaining<=0) break;
                ulTaskNotifyTake(pdTRUE,std::max<TickType_t>(1,pdMS_TO_TICKS(
                    static_cast<uint32_t>(std::min<int64_t>(remaining/1000+1,10)))));
            }
            timing_={}; started_=esp_timer_get_time(); ok_=false;
            if(Eligible()) {
                const auto previous=RecentQueue(started_,queued_)?previous_started_:-1;
                ok_=camera_->CaptureRaw(raw_,&timing_,previous,true);
                if(!Eligible()) { ok_=false; timing_.result="policy_change"; }
            } else timing_.result="policy_change";
            state_.store(Done,std::memory_order_release);
        }
        // No further access to *this after publishing exit.
        exited_.store(true,std::memory_order_release);
    }
};
} // namespace stackchan::perception_capture
