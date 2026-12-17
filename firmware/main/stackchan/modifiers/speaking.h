/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../utils/random.h"
#include <smooth_ui_toolkit.hpp>
#include <hal/hal.h>
#include "../speech_mouth.h"
#include "../events/core/event_scheduler.h"
#include "../port_stage1/port_stage1.h"
#include <cstdint>
#include <esp_log.h>

namespace stackchan {

class SpeakingModifier : public Modifier {
public:
    /**
     * @param destroyAfterMs 持续说话时间（0 为永久，直到手动移除）
     * @param mouthIntervalMs 嘴巴开合频率（默认 180ms）
     * @param enableMotion 是否在说话时伴随头部微动
     */
    SpeakingModifier(uint32_t destroyAfterMs = 0, uint32_t mouthIntervalMs = 180, bool enableMotion = true, bool followPcm = false)
        : _mouth_interval_ms(mouthIntervalMs), _enable_motion(enableMotion), _follow_pcm(followPcm)
    {
        uint32_t now = GetHAL().millis();

        // 销毁计时
        if (destroyAfterMs > 0) {
            _destroy_at.Arm(now, destroyAfterMs);
        }

        // 嘴巴计时
        _next_mouth_tick.Arm(now, _mouth_interval_ms);

        // 动作计时
        if (_enable_motion) {
            _next_motion_tick.Arm(now, Random::getInstance().getInt(1000, 2000));
        }

        _need_get_prev_angles = true;
    }

    void _update(Modifiable& stackchan) override
    {
        if (!stackchan.hasAvatar()) {
            return;
        }

        uint32_t now = GetHAL().millis();

        // 检查销毁逻辑
        if (_destroy_at.Due(now)) {
            stackchan.avatar().mouth().setWeight(0);  // 闭嘴
            requestDestroy();
            return;
        }

        // Reuse the existing mouth feature; actual speaker PCM controls
        // StackChan speech, while legacy callers retain timed animation.
        if (_follow_pcm) {
            // PCM is the signal, not an owner: the policy table decides
            // the single mouth surface. Visibility belongs to scene
            // enter/exit; this follower only writes mouth weight, and
            // only when the avatar surface is the designated writer.
            // Rest/thinking overlays draw their own mouth from the
            // same PCM level, so speech is never double-mouthed.
            const bool fresh = speech_mouth::Fresh(now);
            const auto surface = stage1::CurrentMouthSurface(
                fresh, _pcm_was_fresh, stackchan.avatar().isModifyLocked());
            if (surface == stage1::MouthSurface::Avatar) {
                // Revalidate the cached lease: idle recovery / low
                // battery release the Speaking hold behind our back, and
                // the scene-owns shortcut records no hold at all.
                if (fresh && _lease_held &&
                    !stage1::DisplayFaceHeldBy(stage1::FaceLeaseOwner::Speaking))
                    _lease_held = false;
                if (fresh && !_lease_held)
                    _lease_held = stage1::AcquireDisplayFace(stage1::FaceLeaseOwner::Speaking);
                // Designated writer: visible and driven while PCM flows,
                // regardless of lease outcome (see AvatarMouthDrive).
                // The closing write only runs if we drove the mouth.
                if (stage1::AvatarMouthDrive(surface, fresh)) {
                    stackchan.avatar().mouth().setVisible(true);
                    stackchan.avatar().mouth().setWeight(speech_mouth::Opening(now));
                    _drove_mouth = true;
                } else if (!fresh && _drove_mouth) {
                    stackchan.avatar().mouth().setWeight(0);
                    _drove_mouth = false;
                }
                // Log after setVisible/setWeight: visible/weight
                // must be post-write, or weight always reads 0.
                if (fresh && !_pcm_was_fresh)
                    ESP_LOGI("LIP", "[LIP] pcm fresh surface=avatar lease=%d opening=%u avg=%lu percent=%u visible=%d weight=%d",
                             _lease_held, speech_mouth::Opening(now),
                             static_cast<unsigned long>(speech_mouth::Average()),
                             speech_mouth::GetPercent(),
                             stackchan.avatar().mouth().getVisible(),
                             stackchan.avatar().mouth().getWeight());
                if (!fresh && _lease_held) {
                    stage1::ReleaseDisplayFace(stage1::FaceLeaseOwner::Speaking);
                    _lease_held = false;
                }
            } else {
                if (fresh && !_pcm_was_fresh)
                    ESP_LOGI("LIP", "[LIP] pcm fresh surface=%d lease=%d opening=%u avg=%lu percent=%u visible=%d weight=%d",
                             static_cast<int>(surface), _lease_held,
                             speech_mouth::Opening(now),
                             static_cast<unsigned long>(speech_mouth::Average()),
                             speech_mouth::GetPercent(),
                             stackchan.avatar().mouth().getVisible(),
                             stackchan.avatar().mouth().getWeight());
                if (_lease_held) {
                    stage1::ReleaseDisplayFace(stage1::FaceLeaseOwner::Speaking);
                    _lease_held = false;
                }
                _drove_mouth = false;
            }
            _pcm_was_fresh = fresh;
        } else if (_next_mouth_tick.Due(now)) {
            _next_mouth_tick.Arm(now, _mouth_interval_ms);
            animate_mouth(stackchan.avatar());
        }

        // 身体微动动作
        if (_enable_motion && _next_motion_tick.Due(now)) {
            // 随机下一个动作的时间 (1.5s ~ 2.5s)
            _next_motion_tick.Arm(now, Random::getInstance().getInt(1500, 2500));
            perform_subtle_speaking_motion(stackchan);
        }
    }

private:
    void animate_mouth(avatar::Avatar& avatar)
    {
        _is_mouth_open = !_is_mouth_open;
        auto& random   = Random::getInstance();

        int weight = _is_mouth_open ? random.getInt(_open_min_weight, _open_max_weight)
                                    : random.getInt(_close_min_weight, _close_max_weight);

        avatar.mouth().setWeight(weight);
    }

    void perform_subtle_speaking_motion(Modifiable& stackchan)
    {
        auto& motion = stackchan.motion();
        if (motion.isMoving()) {
            return;
        }

        uitk::Vector2i current_actual_angles = motion.getCurrentAngles();

        if (_need_get_prev_angles) {
            _prev_angles          = current_actual_angles;
            _need_get_prev_angles = false;
        } else {
            // If there is a large external movement
            // sync the baseline angles to preventsnapping back to old position
            const int32_t threshold = 300;
            int32_t diff_x          = std::abs(current_actual_angles.x - _prev_angles.x);
            int32_t diff_y          = std::abs(current_actual_angles.y - _prev_angles.y);

            if (diff_x > threshold || diff_y > threshold) {
                _prev_angles = current_actual_angles;
            }
        }

        int32_t target_yaw   = _prev_angles.x;
        int32_t target_pitch = _prev_angles.y;

        int action = Random::getInstance().getInt(0, 10);
        int speed  = Random::getInstance().getInt(100, 200);  // 说话时的动作都很慢

        if (action < 5) {
            // 动作 A：轻微点头 (Nod)
            target_pitch += Random::getInstance().getInt(-20, 50);
        } else {
            // 动作 B：轻微摆头 (Yaw drift)
            target_yaw += Random::getInstance().getInt(-40, 40);
            target_pitch += Random::getInstance().getInt(-20, 20);
        }

        motion.moveWithSpeed(target_yaw, target_pitch, speed);
    }

    // 配置常量
    const int _open_min_weight  = 40;
    const int _open_max_weight  = 80;
    const int _close_min_weight = 0;
    const int _close_max_weight = 20;

    // 计时状态
    events::EventScheduler::Deadline _destroy_at, _next_mouth_tick, _next_motion_tick;
    uint32_t _mouth_interval_ms;

    bool _enable_motion        = false;
    bool _follow_pcm            = false;
    bool _pcm_was_fresh         = false;
    bool _drove_mouth = false;
    bool _lease_held            = false;
    bool _is_mouth_open        = false;
    bool _need_get_prev_angles = true;

    uitk::Vector2i _prev_angles;
};

}  // namespace stackchan
