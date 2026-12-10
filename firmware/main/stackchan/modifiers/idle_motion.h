/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../events/core/controller_events.h"
#include "../events/core/event_scheduler.h"
#include "../port_stage1/port_stage1.h"
#include "../utils/random.h"
#include <smooth_ui_toolkit.hpp>
// #include <mooncake_log.h>
#include <hal/hal.h>
#include <cstdint>

namespace stackchan {

/**
 * @brief
 *
 */
class IdleMotionModifier : public Modifier {
public:
    IdleMotionModifier(uint32_t interval_min = 4000, uint32_t interval_max = 8000)
        : _interval_min(interval_min), _interval_max(interval_max)
    {
        _next_tick.Arm(GetHAL().millis(), 1000);  // 启动 1 秒后开始第一次动作
    }

    void pause()
    {
        _paused = true;
    }
    void resume()
    {
        if (_paused) {
            _paused    = false;
            _next_tick.Arm(GetHAL().millis(), 500);
        }
    }

    void _update(Modifiable& stackchan) override
    {
        const uint32_t now = GetHAL().millis();
        if (!_next_tick.Due(now)) return;

        // Always consume a due opportunity, even if a scene or a previous
        // movement owns the neck. Never begin a stale motion after it ends.
        _next_tick.Arm(now, Random::getInstance().getInt(_interval_min, _interval_max));
        if (_paused || !stackchan.hasAvatar() || stage1::IsIdleServoMotionBlocked() ||
            stage1::IsConversationFaceActive() || stackchan.motion().isModifyLocked() ||
            stackchan.motion().isMoving()) return;

        stage1::ManagedControllers().idle_motion.Run(stage1::ManagedEvents(), now, stackchan.motion(),
            [&](events::Token event) { perform_idle_motion(stackchan, event); });
    }

private:
    void perform_idle_motion(Modifiable& stackchan, events::Token event)
    {
        auto& motion = stackchan.motion();
        if (motion.isModifyLocked()) {
            return;
        }

        int action = Random::getInstance().getInt(0, 100);

        if (action < 50) {
            // 【动作 1：随意环视】使用归一化坐标 (-1.0 ~ 1.0)
            float target_x = Random::getInstance().getFloat(-0.4f, 0.4f);   // 左右看
            float target_y = Random::getInstance().getFloat(-0.95f, 0.2f);  // 上下看
            int speed      = Random::getInstance().getInt(150, 300);

            // mclog::info("action 1: look at normalized ({}, {}) in speed {}", target_x, target_y, speed);
            motion.lookAtNormalized(target_x, target_y, speed, event);
        } else if (action < 80) {
            // 【动作 2：微小的观察动作】基于当前位置的小偏移
            auto current = motion.getCurrentAngles();  // Vector2i(yaw, pitch)

            int diff_yaw   = Random::getInstance().getInt(-150, 150);
            int diff_pitch = Random::getInstance().getInt(-80, 80);

            int target_yaw   = uitk::clamp(current.x + diff_yaw, -800, 800);
            int target_pitch = uitk::clamp(current.y + diff_pitch, 0, 600);
            int speed        = Random::getInstance().getInt(100, 250);

            // mclog::info("action 2: small move to ({}, {}) in speed {}", target_yaw, target_pitch, speed);
            motion.moveWithSpeed(target_yaw, target_pitch, speed, event);
        } else if (action < 90) {
            // 【动作 3：快速撇一眼】速度快，跨度中等
            int target_yaw   = Random::getInstance().getInt(-500, 500);
            int target_pitch = Random::getInstance().getInt(100, 400);
            int speed        = Random::getInstance().getInt(250, 400);

            // mclog::info("action 3: quick glance to ({}, {}) in speed {}", target_yaw, target_pitch, speed);
            motion.moveWithSpeed(target_yaw, target_pitch, speed, event);
        } else {
            // 【动作 4：yaw 回正】
            int target_pitch = Random::getInstance().getInt(50, 400);
            int speed        = Random::getInstance().getInt(100, 300);

            // mclog::info("action 4: go home to (0, {}) in speed {}", target_pitch, speed);
            motion.moveWithSpeed(0, target_pitch, speed, event);
        }
    }

    uint32_t _interval_min;
    uint32_t _interval_max;
    events::EventScheduler::Deadline _next_tick;
    bool _paused        = false;
};

}  // namespace stackchan
