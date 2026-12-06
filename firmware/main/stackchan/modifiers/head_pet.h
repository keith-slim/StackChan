/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../port_stage1/port_stage1.h"
#include "../controllers/expression/touch_reaction_controller.h"
#include <atomic>

namespace stackchan {
class HeadPetModifier : public Modifier {
public:
    explicit HeadPetModifier(uint32_t restoreDelayMs = 3000) : restore_delay_ms_(restoreDelayMs) {
        signal_connection_ = GetHAL().onHeadPetGesture.connect([this](HeadPetGesture gesture) {
            if (gesture == HeadPetGesture::SwipeForward || gesture == HeadPetGesture::SwipeBackward)
                swipe_.store(true);
            else if (gesture == HeadPetGesture::Release) release_.store(true);
        });
    }
    ~HeadPetModifier() { GetHAL().onHeadPetGesture.disconnect(signal_connection_); }
    void onFaceTakeover(Modifiable&) override {
        swipe_.store(false);
        release_.store(false);
        stage1::TouchReaction().Takeover(GetHAL().millis(), true);
    }
    void _update(Modifiable& sc) override {
        const uint32_t now = GetHAL().millis();
        if (stage1::IsAutonomousSceneActive() || stage1::IsConversationFaceActive()) {
            swipe_.store(false);
            release_.store(false);
            stage1::TouchReaction().Takeover(now, false);
            return;
        }
        if (sc.avatar().isModifyLocked()) { onFaceTakeover(sc); return; }
        if (swipe_.exchange(false)) stage1::TouchReaction().Swipe(sc, now);
        if (release_.exchange(false)) stage1::TouchReaction().Release(now, restore_delay_ms_);
        stage1::TouchReaction().Tick(now);
    }
private:
    int signal_connection_;
    std::atomic_bool swipe_{false}, release_{false};
    uint32_t restore_delay_ms_;
};
} // namespace stackchan
