/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <stackchan/controllers/subtitle/subtitle_controller.h>
#include <stackchan/events/core/event_manager.h>
#include <display/lvgl_display/lvgl_display.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_timer.h>
#include <memory>
#include <deque>
#include <string>
#include <cstdint>
#include <atomic>
#include <stackchan/avatar/avatar/elements/emotion.h>
#include <hal/utils/psram_allocator.h>
#include <apps/common/status_bar/battery_indicator.h>

class StackChanAvatarDisplay : public LvglDisplay {
private:
    std::unique_ptr<view::BatteryIndicator> battery_indicator_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_       = nullptr;
    int speaking_modifier_id_           = -1;
    bool speaking_animation_active_     = false;
    int idle_motion_modifier_id_        = -1;
    int idle_expression_modifier_id_    = -1;
    int blink_modifier_id_              = -1;
    lv_timer_t* idle_recovery_timer_       = nullptr;
    bool is_sleeping_                   = false;
    stackchan::stage1::SubtitleController subtitles_;
    uint8_t idle_motion_level_          = 2;

    class ExpressionController {
    public:
        using Emotion = stackchan::avatar::Emotion;
        bool Active() const { return speech_emotion_active_; }
        bool Explicit() const { return speech_emotion_explicit_; }
        bool Running() const { return speech_conversation_running_; }
        Emotion Before() const { return speech_emotion_before_; }
        void SetRunning(bool running) { speech_conversation_running_ = running; }
        void Capture(Emotion previous, bool explicit_emotion = false) {
            if (!speech_emotion_active_) {
                speech_emotion_before_ = previous;
                speech_emotion_active_ = true;
            }
            if (explicit_emotion) speech_emotion_explicit_ = true;
        }
        void ResetSpeech() { speech_emotion_active_ = speech_emotion_explicit_ = false; }
        void ClearIdlePending() { idle_non_neutral_pending_ = false; }
        bool IdleRestoreDue(uint32_t now, bool new_idle_expression) {
            if (!idle_non_neutral_pending_) {
                idle_non_neutral_since_ = now;
                idle_non_neutral_pending_ = true;
            }
            return new_idle_expression || now - idle_non_neutral_since_ >= 15000;
        }
        bool WakeFaceActive() const { return wake_face_active_; }
        void ArmWakeFace() { wake_face_armed_.store(true); }
        void WaitWakeNeutral() { wake_face_waiting_neutral_ = wake_face_armed_.load(); }
        bool ConsumeWakeNeutral(bool neutral) {
            const bool consumed = wake_face_waiting_neutral_ && neutral;
            wake_face_waiting_neutral_ = false;
            return consumed;
        }
        void ResetWakeFace() {
            wake_face_armed_.store(false);
            wake_face_active_ = wake_face_waiting_neutral_ = false;
        }
        bool ShowWakeFaceSmile(StackChanAvatarDisplay& display);
        void EndWakeFaceSmile(StackChanAvatarDisplay& display, bool resume_listening);
    private:
        // S3 speech-expression lifetime. An explicit llm.emotion outranks the
        // Japanese-text fallback; restore the preceding face after the reply.
        uint32_t idle_non_neutral_since_ = 0;
        bool idle_non_neutral_pending_ = false;
        bool speech_emotion_explicit_ = false;
        bool speech_emotion_active_ = false;
        bool speech_conversation_running_ = false; // LISTENING/SPEAKING, not actual sleep.
        stackchan::avatar::Emotion speech_emotion_before_ = stackchan::avatar::Emotion::Neutral;

        // Wake face discovery is independent of LLM speech emotions.
        // Arming is lock-free on the wake-word path; visual state uses the display lock.
        std::atomic_bool wake_face_armed_{false};
        bool wake_face_active_ = false;
        bool wake_face_waiting_neutral_ = false;
        stackchan::avatar::Emotion wake_face_before_ = stackchan::avatar::Emotion::Neutral;
    };
    ExpressionController expressions_;
    void EndWakeFaceSmile(bool resume_listening = false);
    void FinishSpeakingAnimation();
    void ReconcileIdleLifecycle(bool device_idle);

    lv_obj_t* preview_image_                         = nullptr;
    esp_timer_handle_t preview_timer_                = nullptr;
    std::unique_ptr<LvglImage> preview_image_cached_ = nullptr;

    lv_obj_t* setup_qr_overlay_ = nullptr;
    lv_timer_t* setup_qr_timer_ = nullptr;
    uint32_t setup_qr_started_ms_ = 0;
    int32_t setup_qr_battery_index_ = -1;
    stackchan::events::Token setup_qr_event_;
    bool CreateSetupQr(const std::string& url); // caller owns LVGL lock
    void ClearSetupQr(); // physical UI cleanup only; called by event stop
    void HideSetupQr(); // caller owns the LVGL lock (or is the LVGL timer/event)

    void CreateIdleMotionModifier();

protected:
    virtual bool Lock(int timeout_ms = 0) override;
    virtual void Unlock() override;

public:
    StackChanAvatarDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width, int height,
                           int offset_x, int offset_y, bool mirror_x, bool mirror_y, bool swap_xy);
    virtual ~StackChanAvatarDisplay();

    void InitializeLcdThemes();

    // Override Display methods to control Robot
    virtual bool SetEmotion(const char* emotion) override;
    virtual void SetChatMessage(const char* role, const char* content) override;
    virtual void RemoveChatMessage(const char* role, const char* content) override;
    bool SupportsStartupSpeech() const override { return true; }
    bool SupportsPcmSubtitleSync() const override { return true; }
    bool AddTextGlyphs(const std::vector<TextGlyph>& glyphs, uint8_t bpp) override;
    virtual void ClearChatMessages() override;
    virtual void SetPreviewImage(std::unique_ptr<LvglImage> image) override;
    virtual void UpdateStatusBar(bool update_all = false) override;
    virtual void SetupUI() override;
    virtual void SetTheme(Theme* theme) override;
    virtual void SetStatus(const char* status) override;
    virtual void ShowNotification(const char* notification, int duration_ms = 3000) override;

    bool ShowSetupQr(const std::string& url);

    void ArmWakeFaceSmile() { expressions_.ArmWakeFace(); }
    bool ShowWakeFaceSmile();
    bool LvglLock();
    void LvglUnlock();
    esp_lcd_panel_io_handle_t GetPanelIOForSd() const { return panel_io_; }
    lv_disp_t* GetLvglDisplay();
};
