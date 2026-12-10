/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../port_stage1/port_stage1.h"
#include "../events/core/event_scheduler.h"
#include <hal/hal.h>
#include <cstdint>
#include <cmath>

namespace stackchan {
class BreathModifier : public Modifier {
public:
    BreathModifier(uint32_t destroyAfterMs = 0, int amplitude = 16, uint32_t breathCycleMs = 6600,
                   uint32_t updateIntervalMs = 600)
        : amplitude_(amplitude), cycle_ms_(breathCycleMs ? breathCycleMs : 1), interval_ms_(updateIntervalMs) {
        last_tick_ = GetHAL().millis();
        if (destroyAfterMs) lifetime_.Arm(last_tick_, destroyAfterMs);
        next_.Arm(last_tick_, interval_ms_);
    }
    void onFaceTakeover(Modifiable& sc) override {
        if (sc.hasAvatar()) Apply(sc, 0);
    }
    void _update(Modifiable& sc) override {
        if (!sc.hasAvatar()) return;
        const uint32_t now = GetHAL().millis();
        if (lifetime_.Due(now)) {
            Apply(sc, 0);
            requestDestroy();
            return;
        }
        const bool blocked = sc.avatar().isModifyLocked() || stage1::IsAutonomousSceneActive() ||
                             stage1::IsConversationFaceActive();
        if (blocked) Apply(sc, 0);
        if (!next_.Due(now)) return;
        next_.Arm(now, interval_ms_);
        // Preserve the cycle across the 32-bit tick rollover.
        phase_ms_ = static_cast<uint32_t>((static_cast<uint64_t>(phase_ms_) + (now - last_tick_)) % cycle_ms_);
        last_tick_ = now;
        if (blocked) return;
        const float phase = static_cast<float>(phase_ms_) / cycle_ms_;
        Apply(sc, static_cast<int>(sinf(phase * 2.0f * M_PI) * amplitude_));
    }
private:
    static void Apply(Modifiable& sc, int offset) {
        sc.avatar().leftEye().setBreathOffset(offset);
        sc.avatar().rightEye().setBreathOffset(offset);
        sc.avatar().mouth().setBreathOffset(offset);
    }
    int amplitude_;
    uint32_t cycle_ms_, interval_ms_, last_tick_ = 0, phase_ms_ = 0;
    events::EventScheduler::Deadline next_, lifetime_;
};
} // namespace stackchan
