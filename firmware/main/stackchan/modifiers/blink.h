/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../port_stage1/port_stage1.h"
#include "../events/core/event_scheduler.h"
#include "../utils/random.h"
#include <hal/hal.h>
#include <cstdint>

namespace stackchan {
class BlinkModifier : public Modifier {
public:
    BlinkModifier(uint32_t destroyAfterMs = 0, uint32_t openIntervalMs = 5200, uint32_t closeIntervalMs = 200)
        : open_ms_(openIntervalMs), close_ms_(closeIntervalMs) {
        const uint32_t now = GetHAL().millis();
        if (destroyAfterMs) lifetime_.Arm(now, destroyAfterMs);
        next_.Arm(now, open_ms_);
    }
    // The underlying weights are no longer overwritten by blinks.
    void resyncEyeWeights() { resync_ = true; }
    void onFaceTakeover(Modifiable& sc) override {
        if (sc.hasAvatar()) Open(sc, GetHAL().millis());
    }
    void _update(Modifiable& sc) override {
        if (!sc.hasAvatar()) return;
        const uint32_t now = GetHAL().millis();
        if (lifetime_.Due(now)) {
            Open(sc, now);
            requestDestroy();
            return;
        }
        if (sc.avatar().isModifyLocked() || stage1::IsAutonomousSceneActive() ||
            stage1::IsConversationFaceActive()) {
            Open(sc, now);
            return;
        }
        if (resync_) { Open(sc, now); resync_ = false; }
        if (!next_.Due(now)) return;
        closed_ = !closed_;
        Apply(sc, closed_);
        next_.Arm(now, closed_ ? close_ms_ :
            open_ms_ + Random::getInstance().getInt(0, 500));
    }
private:
    void Open(Modifiable& sc, uint32_t now) {
        if (!closed_) return;
        Apply(sc, false);
        closed_ = false;
        next_.Arm(now, open_ms_);
    }
    static void Apply(Modifiable& sc, bool closed) {
        sc.avatar().leftEye().setBlinkClosed(closed);
        sc.avatar().rightEye().setBlinkClosed(closed);
    }
    events::EventScheduler::Deadline next_, lifetime_;
    uint32_t open_ms_, close_ms_;
    bool closed_ = false, resync_ = false;
};
} // namespace stackchan
