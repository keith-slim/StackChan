/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "stackchan_display.h"
#include <stackchan/events/core/controller_events.h>
#include <stackchan/config/low_battery.h>
#include <application.h>
#include <stackchan/port_stage1/port_stage1.h>
#include <stackchan/controllers/lighting/lighting_controller.h>
#include <stackchan/modifiers/idle_lifecycle.h>
#include <stackchan/speech_mouth.h>
#include <stackchan/port_stage1/speech_emotion.h>
#include <stackchan/port_stage1/conversation_perception_policy.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_err.h>
#include <esp_lvgl_port.h>
#include <esp_psram.h>
#include <vector>
#include <cstring>
#include <src/misc/cache/lv_cache.h>
#include <settings.h>
#include <lvgl.h>
#include <lvgl_theme.h>
#include <stackchan/stackchan.h>
#include <assets/lang_config.h>
#include <hal/hal.h>
#include <algorithm>
#include <atomic>
#include <cstdlib>

using namespace stackchan;
using namespace stackchan::avatar;

#define TAG "StackChanAvatarDisplay"

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);
LV_FONT_DECLARE(BUILTIN_ICON_FONT);
LV_FONT_DECLARE(font_material_symbols_30_4);

namespace {
// Read by the StackChan update task and written under the display lock.
static std::atomic_bool _is_xiaozhi_idle{false};

// The cached wake reply is local PCM in the opening conversation, not
// the first model response. Preserve the wake-face arm until listening.
bool IsLocalWakeReply()
{
    auto& app = Application::GetInstance();
    return app.IsAnnouncementActive() && !app.IsStandaloneSpeechActive();
}

stackchan::idle_lifecycle::State CurrentIdleState(bool device_idle, bool explicit_sleep)
{
    return {device_idle,
            Application::GetInstance().IsStandaloneSpeechActive(),
            stackchan::stage1::IsAutonomousSceneActive(),
            stackchan::stage1::IsConversationFaceActive(),
            stackchan::stage1::IsWakeSequenceActive(),
            explicit_sleep,
            Application::GetInstance().IsWakeWordHandoffPending()};
}
}

// Audio output worker publishes only a scalar; LVGL reads it independently.
extern "C" void stackchan_speech_pcm_average(uint32_t average)
{
    stackchan::speech_mouth::Observe(average, GetHAL().millis());
}

// AFE task (prio4/core1) thins micro wake-word inference while speaker
// PCM flows, so the prio3 update/LVGL tasks are not starved during speech.
extern "C" bool stackchan_speech_playing()
{
    return stackchan::speech_mouth::Playing() ||
           stackchan::speech_mouth::Fresh(GetHAL().millis());
}

// Have to register themes, so the asset apply can update the text font
void StackChanAvatarDisplay::InitializeLcdThemes()
{
    auto text_font       = std::make_shared<LvglBuiltInFont>(&BUILTIN_TEXT_FONT);
    auto icon_font       = std::make_shared<LvglBuiltInFont>(&BUILTIN_ICON_FONT);
    auto large_icon_font = std::make_shared<LvglBuiltInFont>(&font_material_symbols_30_4);

    // light theme
    auto light_theme = new LvglTheme("light");
    light_theme->set_background_color(lv_color_hex(0xFFFFFF));        // rgb(255, 255, 255)
    light_theme->set_text_color(lv_color_hex(0x000000));              // rgb(0, 0, 0)
    light_theme->set_chat_background_color(lv_color_hex(0xE0E0E0));   // rgb(224, 224, 224)
    light_theme->set_user_bubble_color(lv_color_hex(0x00FF00));       // rgb(0, 128, 0)
    light_theme->set_assistant_bubble_color(lv_color_hex(0xDDDDDD));  // rgb(221, 221, 221)
    light_theme->set_system_bubble_color(lv_color_hex(0xFFFFFF));     // rgb(255, 255, 255)
    light_theme->set_system_text_color(lv_color_hex(0x000000));       // rgb(0, 0, 0)
    light_theme->set_border_color(lv_color_hex(0x000000));            // rgb(0, 0, 0)
    light_theme->set_low_battery_color(lv_color_hex(0x000000));       // rgb(0, 0, 0)
    light_theme->set_text_font(text_font);
    light_theme->set_icon_font(icon_font);
    light_theme->set_large_icon_font(large_icon_font);

    // dark theme
    auto dark_theme = new LvglTheme("dark");
    dark_theme->set_background_color(lv_color_hex(0x000000));        // rgb(0, 0, 0)
    dark_theme->set_text_color(lv_color_hex(0xFFFFFF));              // rgb(255, 255, 255)
    dark_theme->set_chat_background_color(lv_color_hex(0x1F1F1F));   // rgb(31, 31, 31)
    dark_theme->set_user_bubble_color(lv_color_hex(0x00FF00));       // rgb(0, 128, 0)
    dark_theme->set_assistant_bubble_color(lv_color_hex(0x222222));  // rgb(34, 34, 34)
    dark_theme->set_system_bubble_color(lv_color_hex(0x000000));     // rgb(0, 0, 0)
    dark_theme->set_system_text_color(lv_color_hex(0xFFFFFF));       // rgb(255, 255, 255)
    dark_theme->set_border_color(lv_color_hex(0xFFFFFF));            // rgb(255, 255, 255)
    dark_theme->set_low_battery_color(lv_color_hex(0xFF0000));       // rgb(255, 0, 0)
    dark_theme->set_text_font(text_font);
    dark_theme->set_icon_font(icon_font);
    dark_theme->set_large_icon_font(large_icon_font);

    auto& theme_manager = LvglThemeManager::GetInstance();
    theme_manager.RegisterTheme("light", light_theme);
    theme_manager.RegisterTheme("dark", dark_theme);
}

StackChanAvatarDisplay::StackChanAvatarDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                                               int width, int height, int offset_x, int offset_y, bool mirror_x,
                                               bool mirror_y, bool swap_xy)
    : LvglDisplay(), panel_io_(panel_io), panel_(panel)
{
    width_  = width;
    height_ = height;

    // Initialize LCD themes
    InitializeLcdThemes();

    // Load theme from settings
    Settings settings("display", false);
    std::string theme_name = settings.GetString("theme", "light");
    current_theme_         = LvglThemeManager::GetInstance().GetTheme(theme_name);

    // Draw white screen
    std::vector<uint16_t> buffer(width_, 0xFFFF);
    for (int y = 0; y < height_; y++) {
        esp_lcd_panel_draw_bitmap(panel_, 0, y, width_, y + 1, buffer.data());
    }

    // Set the display to on
    ESP_LOGI(TAG, "Turning display on");
    {
        esp_err_t __err = esp_lcd_panel_disp_on_off(panel_, true);
        if (__err == ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "Panel does not support disp_on_off; assuming ON");
        } else {
            ESP_ERROR_CHECK(__err);
        }
    }

    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

#if CONFIG_SPIRAM
    // lv image cache, currently only PNG is supported
    size_t psram_size_mb = esp_psram_get_size() / 1024 / 1024;
    if (psram_size_mb >= 8) {
        lv_image_cache_resize(2 * 1024 * 1024, true);
        ESP_LOGI(TAG, "Use 2MB of PSRAM for image cache");
    } else if (psram_size_mb >= 2) {
        lv_image_cache_resize(512 * 1024, true);
        ESP_LOGI(TAG, "Use 512KB of PSRAM for image cache");
    }
#endif

    ESP_LOGI(TAG, "Initialize LVGL port");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    // port_cfg.task_priority   = 20;
    port_cfg.task_priority = 3;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    lvgl_port_init(&port_cfg);

    ESP_LOGI(TAG, "Adding LCD display");
    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle      = panel_io_,
        .panel_handle   = panel_,
        .control_handle = nullptr,
        // The CoreS3 ILI9342E uses SPI DMA. Allocate the single 8-line
        // draw buffer in DMA-capable internal RAM so the SPI driver does not
        // need to allocate a temporary DMA-compatible copy for each flush.
        // LVGL's separate 512KB heap remains in PSRAM.
        .buffer_size    = static_cast<uint32_t>(width_ * 8),
        .double_buffer  = false,
        .trans_size     = 0,
        .hres           = static_cast<uint32_t>(width_),
        .vres           = static_cast<uint32_t>(height_),
        .monochrome     = false,
        .rotation =
            {
                .swap_xy  = swap_xy,
                .mirror_x = mirror_x,
                .mirror_y = mirror_y,
            },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags =
            {
                .buff_dma     = 1,
                .buff_spiram  = 0,
                .sw_rotate    = 0,
                .swap_bytes   = 1,
                .full_refresh = 0,
                .direct_mode  = 0,
            },
    };

    display_ = lvgl_port_add_disp(&display_cfg);
    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add display");
        return;
    }

    if (offset_x != 0 || offset_y != 0) {
        lv_display_set_offset(display_, offset_x, offset_y);
    }

    // Create a timer to hide the preview image
    esp_timer_create_args_t preview_timer_args = {
        .callback =
            [](void* arg) {
                StackChanAvatarDisplay* display = static_cast<StackChanAvatarDisplay*>(arg);
                display->SetPreviewImage(nullptr);
            },
        .arg                   = this,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "preview_timer",
        .skip_unhandled_events = false,
    };
    esp_timer_create(&preview_timer_args, &preview_timer_);

    // Create boot logo label if not warm boot
    if (GetHAL().getWarmRebootTarget() < 0) {
        ESP_LOGI(TAG, "Create boot logo label");
        Lock();
        {
            uitk::lvgl_cpp::ScreenActive screen;
            screen.setBgColor(lv_color_hex(0x000000));
        }
        GetHAL().bootLogo = std::make_unique<BootLogo>();
        Unlock();
    }

    // Robot will be created later in SetupXiaoZhiUI()
}

StackChanAvatarDisplay::~StackChanAvatarDisplay()
{
    ESP_LOGI(TAG, "Destroying StackChanAvatarDisplay");
    HideSetupQr();
    subtitles_.ResetSubtitleQueue();
    battery_indicator_.reset();
    stackchan::stage1::Stop(); // Remove scene children before LVGL / avatar teardown.
    if (idle_recovery_timer_) {
        lv_timer_delete(idle_recovery_timer_);
        idle_recovery_timer_ = nullptr;
    }

    if (preview_timer_ != nullptr) {
        esp_timer_stop(preview_timer_);
        esp_timer_delete(preview_timer_);
    }

    if (preview_image_ != nullptr) {
        lv_obj_del(preview_image_);
    }

    auto& stackchan = GetStackChan();
    if (stackchan.hasAvatar()) {
        stackchan.resetAvatar();
    }
}

bool StackChanAvatarDisplay::Lock(int timeout_ms)
{
    return lvgl_port_lock(timeout_ms);
}

void StackChanAvatarDisplay::Unlock()
{
    lvgl_port_unlock();
}

lv_disp_t* StackChanAvatarDisplay::GetLvglDisplay()
{
    return display_;
}

#include <hal/board/hal_bridge.h>

void StackChanAvatarDisplay::SetupUI()
{
    // Prevent duplicate calls - if already called, return early
    if (setup_ui_called_) {
        ESP_LOGW(TAG, "SetupUI() called multiple times, skipping duplicate call");
        return;
    }

    Display::SetupUI();  // Mark SetupUI as called

    auto& stackchan = GetStackChan();

    if (stackchan.hasAvatar()) {
        ESP_LOGW(TAG, "Avatar already created");
        return;
    }

    DisplayLockGuard lock(this);

    ESP_LOGI(TAG, "Creating Stack-chan Avatar...");

    auto avatar = std::make_unique<DefaultAvatar>();
    // Use the same active font profile that Xiaozhi advertises for Glyph
    // Push. A private Montserrat label would not see the fallback glyphs.
    auto speech_font = current_theme_ ? current_theme_->GetTextFont() : nullptr;
    avatar->init(lv_screen_active(),
                 speech_font && speech_font->font() ? speech_font->font()
                                                   : &lv_font_montserrat_16);
    avatar->getPanel()->onClick().connect([]() {
        // S3: a screen tap during sleep wakes the avatar first. It must
        // not toggle the Xiaozhi chat state on the same touch.
        if (stackchan::stage1::RequestWakeTouch("screen_click")) return;
        // タップ自体では昼寝抽選を延期しない。実際に会話が始まれば、
        // Xiaozhiの通常の状態遷移が待機解除を通知する。
        static uint32_t last_toggle_tick = 0;
        const uint32_t now               = GetHAL().millis();
        if (last_toggle_tick != 0 && now - last_toggle_tick < 2000) {
            return;
        }

        if (hal_bridge::is_xiaozhi_ready()) {
            last_toggle_tick = now;
            hal_bridge::toggle_xiaozhi_chat_state();
        }
    });

    stackchan.attachAvatar(std::move(avatar));
    // Sibling of the avatar panel: sleep/theatre face overlays cannot cover
    // the indicator; the existing photo preview still owns the full screen.
    battery_indicator_ = std::make_unique<view::BatteryIndicator>(lv_screen_active(), 0xffffff, true);
    battery_indicator_->Align(LV_ALIGN_TOP_RIGHT, -4, 3);
    stackchan::stage1::Start();
    stackchan.addModifier(std::make_unique<BreathModifier>());
    blink_modifier_id_ = stackchan.addModifier(std::make_unique<BlinkModifier>());
    // Permanent PCM lip-sync follower; it only writes while speaker PCM
    // is fresh, so a missed/coalesced SPEAKING status cannot silence it.
    speaking_modifier_id_ = stackchan.addModifier(
        std::make_unique<SpeakingModifier>(0, 180, false, true));
    stackchan.addModifier(std::make_unique<HeadPetModifier>());
    stackchan.addModifier(std::make_unique<ImuEventModifier>());

    preview_image_ = lv_image_create(lv_screen_active());
    lv_obj_set_size(preview_image_, 320, 240);
    lv_obj_align(preview_image_, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);

    // GetHAL().startStackChanAutoUpdate(24);

    auto config        = hal_bridge::get_xiaozhi_config();
    idle_motion_level_ = config.idleRandomMovementLevel;

    // Apply one idle/voice lifecycle policy after a missed STANDBY.
    // LVGL timers run under the LVGL task's existing display lock.
    idle_recovery_timer_ = lv_timer_create([](lv_timer_t* timer) {
        auto* self = static_cast<StackChanAvatarDisplay*>(lv_timer_get_user_data(timer));
        if (!self || !GetStackChan().hasAvatar() || stackchan::low_battery::Active()) return;
        const auto decision = stackchan::idle_lifecycle::Resolve(CurrentIdleState(
            Application::GetInstance().GetDeviceState() == kDeviceStateIdle,
            self->is_sleeping_));
        if (!decision.audio_finished) return;
        self->EndWakeFaceSmile();
        if (self->speaking_animation_active_ || self->subtitles_.Speaking() ||
            self->expressions_.Active()) {
            ESP_LOGW(TAG, "[IDLE_RECOVERY] completing missed speech end (mouth=%d subtitle=%d)",
                     self->speaking_animation_active_, self->subtitles_.Speaking());
            self->FinishSpeakingAnimation();
        }
        // Restore both idle modifiers and the StackChan update cadence.
        // The normal STANDBY callback uses this same reconciliation.
        self->ReconcileIdleLifecycle(true);
    }, 2000, this);

    ESP_LOGI(TAG, "Avatar created and started");
}

bool StackChanAvatarDisplay::LvglLock()
{
    if (!Lock(30000)) {
        ESP_LOGE("Display", "Failed to lock display");
        return false;
    }
    return true;
}

void StackChanAvatarDisplay::LvglUnlock()
{
    Unlock();
}

void StackChanAvatarDisplay::CreateIdleMotionModifier()
{
    auto& stackchan = GetStackChan();

    switch (idle_motion_level_) {
        case 0:
            idle_motion_modifier_id_ = -1;
            return;
        case 1:
            idle_motion_modifier_id_ = stackchan.addModifier(std::make_unique<IdleMotionModifier>(8000, 12000));
            return;
        case 3:
            idle_motion_modifier_id_ = stackchan.addModifier(std::make_unique<IdleMotionModifier>(2000, 4000));
            return;
        case 2:
        default:
            idle_motion_modifier_id_ = stackchan.addModifier(std::make_unique<IdleMotionModifier>());
            return;
    }
}

bool StackChanAvatarDisplay::ExpressionController::ShowWakeFaceSmile(StackChanAvatarDisplay& display)
{
    if (stackchan::low_battery::Active()) return false;
    // Called by the existing perception worker, never the audio feed task.
    auto& app = Application::GetInstance();
    if (!wake_face_armed_.load() ||
        !stackchan::stage1::WakeFaceMayShow(app.GetDeviceState(), app.IsStandaloneSpeechActive()))
        return false;
    if (!display.Lock(10)) return false;
    auto& sc = GetStackChan();
    bool shown = false;
    if (wake_face_armed_.load() && !wake_face_active_ && !wake_face_waiting_neutral_ &&
        sc.hasAvatar() && stackchan::stage1::WakeFaceMayShow(app.GetDeviceState(), app.IsStandaloneSpeechActive()) &&
        !display.is_sleeping_ &&
        !stackchan::stage1::IsSleepSceneActive() && !stackchan::stage1::IsWakeSequenceActive()) {
        // The listening pose otherwise redraws neutral eye/mouth geometry on every update.
        stackchan::stage1::SetConversationPose(sc, stackchan::stage1::ConversationPose::None);
        sc.prepareFaceTakeover();
        if (!stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::WakeSmile)) { display.Unlock(); return false; }
        wake_face_before_ = sc.avatar().getEmotion();
        sc.avatar().setEmotion(Emotion::Happy);
        if (auto* blink = static_cast<BlinkModifier*>(sc.getModifier(display.blink_modifier_id_)))
            blink->resyncEyeWeights();
        wake_face_active_ = true;
        shown = true;
        ESP_LOGI(TAG, "[EMOTION] wake face found: happy");
    }
    display.Unlock();
    return shown;
}

void StackChanAvatarDisplay::ExpressionController::EndWakeFaceSmile(StackChanAvatarDisplay& display, bool resume_listening)
{
    // All callers already hold the display lock (including the LVGL idle timer).
    wake_face_armed_.store(false);
    wake_face_waiting_neutral_ = false;
    if (!wake_face_active_) return;
    wake_face_active_ = false;
    auto& sc = GetStackChan();
    if (!sc.hasAvatar()) return;
    if (stackchan::stage1::DisplayFaceOwned() && sc.avatar().getEmotion() == Emotion::Happy) {
        sc.avatar().setEmotion(wake_face_before_);
        if (auto* blink = static_cast<BlinkModifier*>(sc.getModifier(display.blink_modifier_id_)))
            blink->resyncEyeWeights();
    }
    stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::WakeSmile);
    // Preserve the existing listening-complete nod and thinking animation.
    if (resume_listening && Application::GetInstance().GetDeviceState() == kDeviceStateListening &&
        !stackchan::stage1::IsWakeSequenceActive())
        stackchan::stage1::SetConversationPose(sc, stackchan::stage1::ConversationPose::Listening);
    ESP_LOGI(TAG, "[EMOTION] wake face smile ended");
}

bool StackChanAvatarDisplay::ShowWakeFaceSmile()
{
    return expressions_.ShowWakeFaceSmile(*this);
}
void StackChanAvatarDisplay::EndWakeFaceSmile(bool resume_listening)
{
    expressions_.EndWakeFaceSmile(*this, resume_listening);
}

void StackChanAvatarDisplay::FinishSpeakingAnimation()
{
    stackchan::speech_mouth::SetPlaying(false);
    // One speech-end path for normal status changes and idle recovery.
    auto& stackchan = GetStackChan();
    auto& avatar = stackchan.avatar();
    stackchan::stage1::EndSpeechEffects(stackchan);
    const bool needs_face = stackchan::stage1::IsNapSleepActive() || expressions_.Active() || speaking_animation_active_;
    const bool face = needs_face && stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::Emotion);
    if (face && stackchan::stage1::IsNapSleepActive() &&
        !stackchan::stage1::IsWakeSequenceActive()) {
        avatar.setEmotion(Emotion::Sleepy);
        if (auto* blink = static_cast<BlinkModifier*>(stackchan.getModifier(blink_modifier_id_)))
            blink->resyncEyeWeights();
        ESP_LOGI(TAG, "[SLEEP_DIAG] restored nap face after speech");
    } else if (face && expressions_.WakeFaceActive()) {
        // A local reply finishing is not a new emotion. Keep the smile.
        avatar.setEmotion(Emotion::Happy);
        if (auto* blink = static_cast<BlinkModifier*>(stackchan.getModifier(blink_modifier_id_)))
            blink->resyncEyeWeights();
    } else if (face && expressions_.Active()) {
        avatar.setEmotion(expressions_.Before());
        if (auto* blink = static_cast<BlinkModifier*>(stackchan.getModifier(blink_modifier_id_)))
            blink->resyncEyeWeights();
        ESP_LOGI(TAG, "[EMOTION] restored after reply");
    }
    expressions_.ResetSpeech();

    subtitles_.FinishPlayback();
    if (speaking_animation_active_) {
        speaking_animation_active_ = false;
        if (face) avatar.mouth().setWeight(0);
    }
    stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::Emotion);
}

void StackChanAvatarDisplay::ReconcileIdleLifecycle(bool device_idle)
{
    auto decision = stackchan::idle_lifecycle::Resolve(
        CurrentIdleState(device_idle, is_sleeping_));
    // Restore the existing conversation face before enabling idle expressions.
    if (decision.restore_conversation_face) {
        stackchan::stage1::SetConversationPose(
            GetStackChan(), stackchan::stage1::ConversationPose::None);
        decision = stackchan::idle_lifecycle::Resolve(
            CurrentIdleState(device_idle, is_sleeping_));
        ESP_LOGI(TAG, "[IDLE_RECOVERY] conversation face restored");
    }
    // Shared policy controls update cadence, modifiers and Stage1 standby.
    const bool normal_rate = decision.audio_finished;
    const bool idle = decision.allow_idle_modifiers;
    // An actual application idle state is sufficient to restore Stage1.
    // Requiring an earlier STANDBY callback would defeat missed-STANDBY
    // recovery and leave the nap scheduler stuck in non-standby.
    if (normal_rate) {
        stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::Display);
        stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::Emotion);
        stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::Speaking);
        stackchan::stage1::OnStandby(true);
        stackchan::stage1::ReleaseConversationLighting();
    }
    if (normal_rate && !_is_xiaozhi_idle.load())
        ESP_LOGI(TAG, "[IDLE_RECOVERY] normal StackChan update cadence restored");
    _is_xiaozhi_idle.store(normal_rate);

    auto& sc = GetStackChan();
    if (!idle) {
        expressions_.ClearIdlePending();
        if (idle_motion_modifier_id_ >= 0) {
            sc.removeModifier(idle_motion_modifier_id_);
            idle_motion_modifier_id_ = -1;
        }
        if (idle_expression_modifier_id_ >= 0) {
            sc.removeModifier(idle_expression_modifier_id_);
            idle_expression_modifier_id_ = -1;
        }
        return;
    }
    // Recover any residual expression, not just Doubt. A newly restored
    // idle lifecycle has no speech/scene owner. During established idle,
    // allow temporary head-pet reactions (existing 12s failsafe) to finish
    // before clearing a stuck expression. IMU/locked faces are excluded.
    const bool new_idle_expression = idle_expression_modifier_id_ < 0 ||
        !sc.getModifier(idle_expression_modifier_id_);
    if (sc.avatar().isModifyLocked() || sc.avatar().getEmotion() == Emotion::Neutral) {
        expressions_.ClearIdlePending();
    } else {
        const uint32_t now = GetHAL().millis();
        if (expressions_.IdleRestoreDue(now, new_idle_expression)) {
            sc.prepareFaceTakeover();
            if (!stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::IdleRecovery)) return;
            sc.avatar().setEmotion(Emotion::Neutral);
            sc.avatar().leftEye().setSize(0);
            sc.avatar().rightEye().setSize(0);
            if (auto* blink = static_cast<BlinkModifier*>(sc.getModifier(blink_modifier_id_)))
                blink->resyncEyeWeights();
            expressions_.ClearIdlePending();
            stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::IdleRecovery);
            ESP_LOGI(TAG, "[IDLE_RECOVERY] residual expression restored to neutral");
        }
    }
    // The two modifiers have independent lifetimes (including when the
    // configured motion level is zero). Never infer one from the other.
    if (idle_motion_level_ > 0 &&
        (idle_motion_modifier_id_ < 0 || !sc.getModifier(idle_motion_modifier_id_))) {
        CreateIdleMotionModifier();
        ESP_LOGI(TAG, "[IDLE_RECOVERY] random head motion registered");
    }
    if (idle_expression_modifier_id_ < 0 ||
        !sc.getModifier(idle_expression_modifier_id_)) {
        idle_expression_modifier_id_ =
            sc.addModifier(std::make_unique<IdleExpressionModifier>());
        ESP_LOGI(TAG, "[IDLE_RECOVERY] idle expression registered");
    }
}

bool StackChanAvatarDisplay::SetEmotion(const char* emotion)
{
    auto& stackchan = GetStackChan();

    if (!stackchan.hasAvatar() || !emotion) {
        return false;
    }

    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) return true;

    // Preserve the sleeping scene until an explicit wake animation owns it.
    if (stackchan::stage1::IsNapSleepActive() && !stackchan::stage1::IsWakeSequenceActive()) {
        return true;
    }

    // A local wake reply has no model emotion. Its neutral UI updates
    // must not consume the face-discovery greeting before listening.
    if (IsLocalWakeReply() && strcmp(emotion, "neutral") == 0)
        return true;

    // CONNECTING/LISTENING each emit a normal neutral UI callback.
    // Consume only that callback; subsequent LLM emotions (even neutral)
    // end the temporary greeting before the normal speech emotion is saved.
    const bool wake_ui_neutral = expressions_.ConsumeWakeNeutral(strcmp(emotion, "neutral") == 0);
    if (wake_ui_neutral && expressions_.WakeFaceActive()) return true;
    if (!wake_ui_neutral && !Application::GetInstance().IsWakeWordHandoffPending())
        EndWakeFaceSmile();

    // Audio can enter idle and start a queued sleep scene before its final
    // neutral display callback arrives. Protect ALL shared sleep preparation
    // and sleeping phases, not just the old NapSleep/NightMessage paths.
    // Preserve the existing announcement guards and let real wake requests,
    // conversation status transitions and non-neutral emotions take precedence.
    if (strcmp(emotion, "neutral") == 0 &&
        !stackchan::stage1::IsWakeSequenceActive() &&
        (stackchan::stage1::IsNightBedtimeMessageActive() ||
         (Application::GetInstance().GetDeviceState() == kDeviceStateIdle &&
          stackchan::stage1::IsSleepSceneActive()))) {
        ESP_LOGI(TAG, "[SLEEP_DIAG] ignored sleep trailing neutral");
        return true;
    }

    // Startup speech opens the same WebSocket but is not a wake-word event.
    // Its neutral CONNECTING/IDLE UI update must not reset a sleep/nap scene.
    if (Application::GetInstance().IsAnnouncementActive() &&
        strcmp(emotion, "neutral") == 0)
        return true;
    // A connecting/listening state often sets neutral immediately after a
    // wake word. Do not erase the S3 startled wake animation in that window.
    if (!stackchan::stage1::IsWakeSequenceActive() &&
        !Application::GetInstance().IsAnnouncementActive()) {
        if (expressions_.Running())
            stackchan::stage1::PrepareSpeechExpression(stackchan, "set_emotion");
        else
            stackchan::stage1::CancelForExternalChange(stackchan, "set_emotion");
    }
    // A temporary head-pet/shake must not outlive an explicit speech emotion.
    stackchan.prepareFaceTakeover();
    if (!stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::Emotion)) return true;
    // ESP_LOGE(TAG, "SetEmotion: %s", emotion);

    auto& avatar = stackchan.avatar();
    const auto previous_emotion = avatar.getEmotion();
    bool accepted = true;

    // Map emotion string to stackchan::Emotion
    if (strcmp(emotion, "neutral") == 0) {
        if (is_sleeping_) avatar.setSpeech("");
        is_sleeping_ = false;
        avatar.setEmotion(Emotion::Neutral);
    } else if (strcmp(emotion, "happy") == 0) {
        avatar.setEmotion(Emotion::Happy);
    } else if (strcmp(emotion, "laughing") == 0) {
        avatar.setEmotion(Emotion::Fun);
    } else if (strcmp(emotion, "surprised") == 0) {
        avatar.setEmotion(Emotion::Surprise);
    } else if (strcmp(emotion, "angry") == 0) {
        avatar.setEmotion(Emotion::Angry);
    } else if (strcmp(emotion, "sad") == 0) {
        avatar.setEmotion(Emotion::Sad);
    } else if (strcmp(emotion, "crying") == 0) {
        avatar.setEmotion(Emotion::Sad);
    } else if (strcmp(emotion, "sleepy") == 0) {
        avatar.setEmotion(Emotion::Sleepy);
        // S3 distinguishes a sleepy *spoken emotion* from the sleep state.
        // Keep the legacy Zzz/servo action for explicit non-conversation
        // requests, but never move the neck or clear subtitles for speech.
        if (!expressions_.Running()) {
            avatar.setSpeech("Zzz…");
            is_sleeping_ = true;

            ESP_LOGW(TAG, "Stop idle motion");
            ReconcileIdleLifecycle(Application::GetInstance().GetDeviceState() == kDeviceStateIdle);
            auto& motion = GetStackChan().motion();
            motion.pitchServo().moveWithSpeed(0, 80);
        }

    } else if (strcmp(emotion, "doubtful") == 0) {
        avatar.setEmotion(Emotion::Doubt);
    } else {
        ESP_LOGW(TAG, "Unknown emotion: %s, using NEUTRAL", emotion);
        avatar.setEmotion(Emotion::Neutral);
        accepted = false;
    }

    if (accepted) {
        // This path is used by protocol llm.emotion as well as explicit app
        // commands. Preserve the first pre-reply face if a text cue was
        // already inferred; the explicit emotion always takes precedence.
        expressions_.Capture(previous_emotion, true);
        ESP_LOGI(TAG, "[EMOTION] explicit=%s", emotion);
        if (!stackchan::stage1::IsWakeSequenceActive() &&
            !stackchan::stage1::IsSleepSceneActive())
            stackchan::stage1::UpdateSpeechEffects(stackchan, avatar.getEmotion());
    }

    // Resync blink modifier base eye weights
    auto blink_modifier = static_cast<BlinkModifier*>(stackchan.getModifier(blink_modifier_id_));
    if (blink_modifier) {
        blink_modifier->resyncEyeWeights();
    }

    return accepted;
}


bool StackChanAvatarDisplay::AddTextGlyphs(const std::vector<TextGlyph>& glyphs, uint8_t bpp)
{
    if (!LvglDisplay::AddTextGlyphs(glyphs, bpp)) return false;
    // Standalone asynchronous glyph batches may arrive after the page.
    // Refresh only the current caption, without replay or a new revision.
    DisplayLockGuard lock(this);
    if (lock && !stackchan::low_battery::Active()) subtitles_.RefreshVisibleGlyphs();
    return true;
}

void StackChanAvatarDisplay::SetChatMessage(
    const char* role, const char* content)
{
    if (!setup_ui_called_) {
        ESP_LOGW(TAG, "SetChatMessage called before SetupUI()");
        return;
    }

    if (role == nullptr || content == nullptr) {
        return;
    }

    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) {
        return;
    }

    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) return;

    const bool pcm_caption = strcmp(role, "assistant_tts") == 0;
    const bool assistant = pcm_caption || strcmp(role, "assistant") == 0;

    // Boot fallback is a local hint, not an audio-synchronised TTS subtitle.
    // Never park it in the normal assistant queue waiting for SPEAKING.
    if (strcmp(role, "startup_hint") == 0) {
        subtitles_.ResetSubtitleQueue();
        stackchan::stage1::NotifyExternalSpeech();
        const uint32_t before = stackchan.avatar().speechRevision();
        stackchan.avatar().setSpeech(content);
        // Only track the hint if it actually took the bubble; a refused
        // presentation must not let the timeout clear someone else's text.
        if (stackchan.avatar().speechRevision() != before)
            subtitles_.SetHint(content);
        else
            subtitles_.ClearHint();
        return;
    }
    // During touch wake / startup announcement, the WebSocket CONNECTING
    // transition sends an empty system message. Keep the pending
    // subtitle/display state (including the local startup hint bubble)
    // intact until the first standalone subtitle arrives. This guard must
    // run before ClearHint below.
    if (strcmp(role, "system") == 0 && content[0] == '\0' &&
        Application::GetInstance().IsAnnouncementActive() &&
        (stackchan::stage1::IsWakeSequenceActive() || subtitles_.HasHint())) {
        return;
    }
    if (assistant || strcmp(role, "user") == 0 ||
        strcmp(role, "system") == 0) {
        subtitles_.ClearHint();
    }

    // System/ASR/TTS text takes precedence over the short wake greeting.
    if (strcmp(role, "user") == 0 || strcmp(role, "system") == 0 ||
        assistant)
        stackchan::stage1::NotifyExternalSpeech();

    if (strcmp(role, "user") == 0) {
        if (content[0] != '\0') EndWakeFaceSmile(true);
        // S3 listening-complete animation: show a short visual nod, then
        // the thinking face. The ASR text/audio path is unchanged.
        if (content[0] != '\0')
            stackchan::stage1::BeginListeningComplete(stackchan);
    } else if (strcmp(role, "system") == 0) {
        // システム表示は従来どおり優先
        subtitles_.ResetSubtitleQueue();
        stackchan.avatar().setSpeech(content);


    } else if (strcmp(role, "assistant_tick") == 0 ||
               strcmp(role, "assistant_pause") == 0 ||
               strcmp(role, "assistant_pcm") == 0) {
        subtitles_.OnProgress(role, content);

    } else if (assistant) {
        if (content[0] == '\0') return;
        // The cached reply subtitle is part of the wake prelude, not a
        // model answer that ends the face-discovery greeting.
        if (!IsLocalWakeReply() && !Application::GetInstance().IsWakeWordHandoffPending())
            EndWakeFaceSmile();

        // The existing protocol can stream TTS sentence text without an
        // llm.emotion packet. Match S3's conservative speech heuristics,
        // but never override a model-specified emotion in this reply.
        if (!expressions_.Explicit() && !stackchan::stage1::IsWakeSequenceActive() &&
            !Application::GetInstance().IsAnnouncementActive()) {
            avatar::Emotion inferred;
            if (stackchan::stage1::SpeechEmotionFromText(content, inferred) &&
                stackchan.avatar().getEmotion() != inferred) {
                stackchan::stage1::PrepareSpeechExpression(stackchan, "text_emotion_fallback");
                stackchan.prepareFaceTakeover();
                if (stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::Emotion)) {
                    expressions_.Capture(stackchan.avatar().getEmotion());
                    stackchan.avatar().setEmotion(inferred);
                    if (auto* blink = static_cast<BlinkModifier*>(stackchan.getModifier(blink_modifier_id_)))
                        blink->resyncEyeWeights();
                    ESP_LOGI(TAG, "[EMOTION] S3 text fallback=%d", static_cast<int>(inferred));
                    stackchan::stage1::UpdateSpeechEffects(stackchan, inferred);
                }
            }
        }

        subtitles_.Append(content, pcm_caption);

    }
}

void StackChanAvatarDisplay::RemoveChatMessage(const char* role, const char* content)
{
    if (!role || !content || strcmp(role, "startup_hint") != 0) return;
    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) return;
    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) return;
    subtitles_.RemoveHint(content);
}

void StackChanAvatarDisplay::ClearChatMessages()
{
    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) {
        return;
    }

    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) return;

    // The network may disconnect while the user is still reading the
    // post-speech subtitle review. Keep the timer and unread text alive.
    if (subtitles_.KeepReviewOnClear()) return;

    subtitles_.ClearHint();
    subtitles_.ResetSubtitleQueue();
    stackchan::stage1::NotifyExternalSpeech();
    stackchan.avatar().clearSpeech();

    ESP_LOGI(TAG, "Chat messages cleared");
}

void StackChanAvatarDisplay::SetPreviewImage(std::unique_ptr<LvglImage> image)
{
    DisplayLockGuard lock(this);
    if (preview_image_ == nullptr || (image && stackchan::low_battery::Active())) {
        return;
    }

    if (image == nullptr) {
        esp_timer_stop(preview_timer_);
        lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
        preview_image_cached_.reset();
        return;
    }

    preview_image_cached_ = std::move(image);
    auto img_dsc          = preview_image_cached_->image_dsc();
    // Set image source and show preview image
    lv_image_set_src(preview_image_, img_dsc);
    if (img_dsc->header.w > 0 && img_dsc->header.h > 0) {
        // Scale to fit width
        lv_image_set_scale(preview_image_, 256 * width_ / img_dsc->header.w);
    }

    lv_obj_remove_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(preview_image_);
    esp_timer_stop(preview_timer_);
    ESP_ERROR_CHECK(esp_timer_start_once(preview_timer_, 6000 * 1000));
}

void StackChanAvatarDisplay::ClearSetupQr()
{
    if (setup_qr_timer_) {
        lv_timer_delete(setup_qr_timer_);
        setup_qr_timer_ = nullptr;
    }
    if (setup_qr_overlay_) {
        auto* overlay = setup_qr_overlay_;
        setup_qr_overlay_ = nullptr;
        lv_obj_delete(overlay);
    }
    if (setup_qr_battery_index_ >= 0 && battery_indicator_) {
        battery_indicator_->RestoreIndex(setup_qr_battery_index_);
    }
    setup_qr_battery_index_ = -1;
}

void StackChanAvatarDisplay::HideSetupQr()
{
    const auto token = setup_qr_event_;
    if (!token || !stackchan::stage1::ManagedEvents().Complete(token, GetHAL().millis())) {
        ClearSetupQr();
    }
    setup_qr_event_ = {};
}

bool StackChanAvatarDisplay::ShowSetupQr(const std::string& url)
{
    // MCP runs outside the LVGL task. Never change the conversation state,
    // avatar visibility, motion ownership, or underlying subtitle queue.
    if (!Lock(1000)) return false;
    const bool available = !stackchan::low_battery::Active() &&
        GetStackChan().hasAvatar() && preview_image_ &&
        lv_obj_get_parent(preview_image_) == lv_screen_active() && !url.empty();
    if (!available) {
        Unlock();
        return false;
    }
    HideSetupQr();
    const bool shown = stackchan::stage1::ManagedControllers().setup_qr.Offer(
        stackchan::stage1::ManagedEvents(), GetHAL().millis(),
        [&](const stackchan::events::Context&) {
            return CreateSetupQr(url) ? stackchan::events::Result::Running : stackchan::events::Result::Failed;
        }, &setup_qr_event_, this,
        [](void* owner, const stackchan::events::Context&, stackchan::events::Result) {
            auto* self = static_cast<StackChanAvatarDisplay*>(owner);
            self->setup_qr_event_ = {};
            self->ClearSetupQr();
            return true;
        });
    Unlock();
    return shown;
}

bool StackChanAvatarDisplay::CreateSetupQr(const std::string& url)
{
    auto* overlay = lv_obj_create(lv_screen_active());
    if (!overlay) return false;
    setup_qr_overlay_ = overlay;
    lv_obj_remove_style_all(overlay);
    lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_center(overlay);
    lv_obj_set_style_bg_color(overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(overlay, LV_OPA_COVER, 0);
    lv_obj_remove_flag(overlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(overlay, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(overlay, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(overlay, [](lv_event_t* event) {
        auto* self = static_cast<StackChanAvatarDisplay*>(lv_event_get_user_data(event));
        self->HideSetupQr();
    }, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(overlay, [](lv_event_t* event) {
        auto* self = static_cast<StackChanAvatarDisplay*>(lv_event_get_user_data(event));
        if (self->setup_qr_overlay_ == lv_event_get_target(event)) {
            self->setup_qr_overlay_ = nullptr;
            self->setup_qr_battery_index_ = -1; // parent screen may be deleting its children
            self->HideSetupQr();
        }
    }, LV_EVENT_DELETE, this);

    auto* qr = lv_qrcode_create(overlay);
    if (!qr) { ClearSetupQr(); return false; }
    lv_qrcode_set_size(qr, 168);
    lv_qrcode_set_dark_color(qr, lv_color_black());
    lv_qrcode_set_light_color(qr, lv_color_white());
    lv_qrcode_set_quiet_zone(qr, true);
    if (lv_qrcode_update(qr, url.data(), static_cast<uint32_t>(url.size())) != LV_RESULT_OK) {
        ClearSetupQr(); return false;
    }
    lv_obj_align(qr, LV_ALIGN_CENTER, 0, -4);
    lv_obj_remove_flag(qr, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(qr, LV_OBJ_FLAG_SCROLLABLE);

    auto label = [overlay](const char* text, lv_align_t align, int x, int y) {
        auto* obj = lv_label_create(overlay);
        lv_obj_set_style_text_font(obj, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(obj, lv_color_white(), 0);
        lv_label_set_text(obj, text);
        lv_obj_align(obj, align, x, y);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    };
    label("Web SETUP", LV_ALIGN_TOP_MID, -36, 7);
    label(url.c_str(), LV_ALIGN_BOTTOM_MID, 0, -23);
    label("Tap to close", LV_ALIGN_BOTTOM_MID, 0, -3);
    if (battery_indicator_) setup_qr_battery_index_ = battery_indicator_->BringToFront();

    setup_qr_started_ms_ = lv_tick_get();
    setup_qr_timer_ = lv_timer_create([](lv_timer_t* timer) {
        auto* self = static_cast<StackChanAvatarDisplay*>(lv_timer_get_user_data(timer));
        if (stackchan::low_battery::Active() || !self->setup_qr_overlay_ ||
            lv_obj_get_parent(self->setup_qr_overlay_) != lv_screen_active() ||
            lv_tick_elaps(self->setup_qr_started_ms_) >= 30000) {
            self->HideSetupQr();
        }
    }, 100, this);
    if (!setup_qr_timer_) { ClearSetupQr(); return false; }
    ESP_LOGI(TAG, "[SETUP_QR] displayed for 30 seconds or until tapped");
    return true;
}

void StackChanAvatarDisplay::UpdateStatusBar(bool update_all)
{
    (void)update_all;
    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) HideSetupQr();
    if (battery_indicator_) battery_indicator_->Update();
}

void StackChanAvatarDisplay::SetTheme(Theme* theme)
{
    ESP_LOGI(TAG, "SetTheme: %s", theme->name().c_str());

    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) {
        ESP_LOGE(TAG, "Avatar is invalid");
        return;
    }

    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(theme);
    auto text_font  = lvgl_theme->text_font()->font();

    stackchan.avatar().setSpeechTextFont((void*)text_font);
}

#include <hal/board/hal_bridge.h>
static bool _is_xiaozhi_ready = false;
bool hal_bridge::is_xiaozhi_ready()
{
    return _is_xiaozhi_ready;
}
bool hal_bridge::is_xiaozhi_idle()
{
    return _is_xiaozhi_idle.load();
}

void StackChanAvatarDisplay::SetStatus(const char* status)
{
    // ESP_LOGE(TAG, "SetStatus: %s", status);

    auto& stackchan = GetStackChan();
    if (!stackchan.hasAvatar()) {
        ESP_LOGE(TAG, "Avatar is invalid");
        return;
    }

    auto& avatar = stackchan.avatar();

    DisplayLockGuard lock(this);
    if (stackchan::low_battery::Active()) {
        HideSetupQr();
        // The shutdown scene owns the face, neck and fixed caption.
        // Actual PCM still drives its mouth through the normal audio observer.
        const bool speaking = strcmp(status, Lang::Strings::SPEAKING) == 0;
        stackchan::speech_mouth::SetPlaying(speaking);
        _is_xiaozhi_idle.store(strcmp(status, Lang::Strings::STANDBY) == 0);
        if (_is_xiaozhi_idle.load()) _is_xiaozhi_ready = true;
        subtitles_.ClearForLowBattery();
        expressions_.ResetWakeFace();
        if (preview_image_) {
            esp_timer_stop(preview_timer_);
            lv_obj_add_flag(preview_image_, LV_OBJ_FLAG_HIDDEN);
            preview_image_cached_.reset();
        }
        speaking_animation_active_ = false;
        expressions_.ResetSpeech();
        stackchan::stage1::ReleaseAllDisplayFace();
        return;
    }

    // Alert(ERROR) after a failed snore/sleep-talk connection is not user
    // activity. Do not call OnStandby(false) or reset the nap scheduler.
    // Normal conversation error handling remains unchanged outside NapSleep.
    if (strcmp(status, Lang::Strings::ERROR) == 0 &&
        stackchan::stage1::IsNapSleepActive()) {
        ESP_LOGI(TAG, "[SLEEP_DIAG] ignored sleep audio error status");
        return;
    }

    // Xiaozhi's wake-word path enters CONNECTING before LISTENING. Capture
    // either event while asleep; S3 wake visuals then finish independently
    // of the existing audio connection/microphone processing.
    const bool may_be_word = strcmp(status, Lang::Strings::CONNECTING) == 0 ||
                             strcmp(status, Lang::Strings::LISTENING) == 0;
    const bool standalone_speech = Application::GetInstance().IsStandaloneSpeechActive();
    // Transport status alone is not a new expression. Keep the wake smile
    // through reply playback, connecting/listening and normal speech status.
    // Actual ASR/model text or emotion still ends the greeting as before.
    const bool conversation_speaking = strcmp(status, Lang::Strings::SPEAKING) == 0 &&
        stackchan::stage1::WakeFaceMayShow(Application::GetInstance().GetDeviceState(), standalone_speech);
    if (may_be_word && !standalone_speech) {
        expressions_.WaitWakeNeutral();
    } else if (!conversation_speaking &&
               !Application::GetInstance().IsWakeWordHandoffPending()) {
        // The standalone sleep wake greeting and its intermediate STANDBY
        // must not consume the arm before listening starts.
        EndWakeFaceSmile();
    }
    const bool wake_handoff = may_be_word && !standalone_speech &&
                              stackchan::stage1::RequestWakeWord();
    const bool wake_visual = wake_handoff || stackchan::stage1::IsWakeSequenceActive();
    if (stackchan::stage1::IsNapSleepActive() && !wake_visual && !standalone_speech &&
        strcmp(status, Lang::Strings::STANDBY) != 0) {
        ESP_LOGI(TAG, "[SLEEP_DIAG] ignored status during nap: %s", status);
        return;
    }
    expressions_.SetRunning(
        strcmp(status, Lang::Strings::LISTENING) == 0 ||
        strcmp(status, Lang::Strings::SPEAKING) == 0);
    // CONNECTING is only a transport state for touch-wake speech: do not
    // display a "connecting" bubble before audio-synced subtitles arrive.
    const bool preserve_touch_caption =
        strcmp(status, Lang::Strings::CONNECTING) == 0 &&
        Application::GetInstance().IsAnnouncementActive() && wake_visual;
    // The boot notice must not be interpreted as a wake-word event, nor
    // reset an active night/nap scene just because its speech socket opens.
    if (strcmp(status, Lang::Strings::STANDBY) != 0 && !wake_visual &&
        !standalone_speech) {
        if (strcmp(status, Lang::Strings::SPEAKING) == 0)
            stackchan::stage1::PrepareSpeechExpression(stackchan, "display_status");
        else
            stackchan::stage1::CancelForExternalChange(stackchan, "display_status");
    }
    // Keep hint tracking through the startup announcement's CONNECTING /
    // SPEAKING transitions; its timeout is the backstop removal path.
    if (strcmp(status, Lang::Strings::STANDBY) != 0 &&
        !Application::GetInstance().IsAnnouncementActive())
        subtitles_.ClearHint();

    // Bridge the existing Xiaozhi state transitions to the S3 avatar only.
    // No new speech transport, microphone task or swipe gesture handler.
    bool is_idle = false;

    if (strcmp(status, Lang::Strings::LISTENING) == 0) {
        FinishSpeakingAnimation();
        stackchan::stage1::BeginSpeechTurn(stackchan);

        stackchan::stage1::SetConversationLighting(0, 50, 0);

    } else if (strcmp(status, Lang::Strings::STANDBY) == 0) {
        _is_xiaozhi_ready = true;

        FinishSpeakingAnimation();

        is_idle = true;

        stackchan::stage1::ReleaseConversationLighting();

    } else if (strcmp(status, Lang::Strings::SPEAKING) == 0) {
        subtitles_.BeginPlayback();
        if (!stackchan::stage1::IsAutonomousSceneActive()) stackchan.prepareFaceTakeover();
        stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::Speaking);
        stackchan::speech_mouth::SetPlaying(true);
        speaking_animation_active_ = true;
        if (speaking_modifier_id_ < 0 || !stackchan.getModifier(speaking_modifier_id_)) {
            speaking_modifier_id_ = stackchan.addModifier(
                std::make_unique<SpeakingModifier>(0, 180, false, true));
        }

        if (!wake_visual && !stackchan::stage1::IsSleepSceneActive() &&
            (!standalone_speech || !stackchan::stage1::IsAutonomousSceneActive()))
            stackchan::stage1::StartSpeechEffects(stackchan, expressions_.Active() ?
                avatar.getEmotion() : Emotion::Neutral);
        else
            stackchan::stage1::SetConversationLighting(0, 0, 50);
    } else if (!preserve_touch_caption &&
               !(standalone_speech && strcmp(status, Lang::Strings::CONNECTING) == 0)) {
        avatar.setSpeech(status);
    }

    // Stop mouth animation before capturing the listening pose or restoring
    // the prior face. Otherwise an open lip-sync frame can be saved and
    // restored as a stationary open mouth after speech ends.
    if (strcmp(status, Lang::Strings::LISTENING) == 0 && !wake_visual && !expressions_.WakeFaceActive())
        stackchan::stage1::SetConversationPose(stackchan, stackchan::stage1::ConversationPose::Listening);
    // Close the mouth under the Speaking hold, but only release a hold
    // taken here: the SPEAKING status / speaking modifier may own it.
    const bool speaking_held =
        stackchan::stage1::DisplayFaceHeldBy(stackchan::stage1::FaceLeaseOwner::Speaking);
    if ((strcmp(status, Lang::Strings::LISTENING) == 0 ||
         strcmp(status, Lang::Strings::STANDBY) == 0) &&
        stackchan::stage1::AcquireDisplayFace(stackchan::stage1::FaceLeaseOwner::Speaking)) {
        avatar.mouth().setWeight(0);
        if (!speaking_held)
            stackchan::stage1::ReleaseDisplayFace(stackchan::stage1::FaceLeaseOwner::Speaking);
    }

    if (is_idle) {
        // STANDBY is the normal recovery point, even after an explicit
        // sleepy expression removed both idle modifiers.
        if (is_sleeping_) avatar.setSpeech("");
        is_sleeping_ = false;
        ReconcileIdleLifecycle(true);
    } else {
        ReconcileIdleLifecycle(false);
    }

    // Non-standby transitions still interrupt ordinary idle activity.
    // Standby restoration is shared with the missed-STANDBY recovery above.
    // Startup/standalone speech must not interrupt the sleep scheduler.
    if (!standalone_speech && !is_idle) stackchan::stage1::OnStandby(false);
}

void StackChanAvatarDisplay::ShowNotification(const char* notification, int duration_ms)
{
}
