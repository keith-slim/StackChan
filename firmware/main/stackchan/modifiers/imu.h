/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../port_stage1/port_stage1.h"
#include "../events/core/controller_events.h"
#include "../avatar/decorators/decorators.h"
#include <hal/hal.h>
#include <atomic>
#include <memory>

namespace stackchan::stage1 {
// Stable owner: the event's physical cleanup may outlive the modifier or
// avatar. The signal callback publishes only an atomic intent.
class ImuReactionController {
public:
    void Shake(Modifiable& sc, uint32_t now, uint32_t duration) {
        if (!token_) {
            if (sc.avatar().isModifyLocked()) return;
            if (!ManagedControllers().imu_shake.Offer(ManagedEvents(), now,
                [&](const events::Context&) {
                    owner_ = &sc;
                    auto& av = sc.avatar();
                    left_visible_ = av.leftEye().getVisible();
                    right_visible_ = av.rightEye().getVisible();
                    mouth_weight_ = av.mouth().getWeight();
                    mouth_rotation_ = av.mouth().getRotation();
                    av.setModifyLock(true);
                    face_owned_ = true;
                    av.leftEye().setVisible(false);
                    av.rightEye().setVisible(false);
                    dizzy_ = av.addDecorator(std::make_unique<avatar::DizzyDecorator>(lv_screen_active(), 0, 300));
                    shy_ = av.addDecorator(std::make_unique<avatar::ShyDecorator>(lv_screen_active(), 0));
                    neck_.Reset();
                    neck_owned_ = false;
                    toggle_.Arm(now, 1);
                    return events::Result::Running;
                }, &token_, this, [](void* owner, const events::Context& context, events::Result) {
                    return static_cast<ImuReactionController*>(owner)->Stop(context);
                })) return;
        }
        if (face_owned_ && ManagedEvents().IsRunning(token_)) restore_.Arm(now, duration);
    }
    void Tick(Modifiable& sc, uint32_t now) {
        if (!token_ || !face_owned_ || !ManagedEvents().IsRunning(token_)) return;
        if (restore_.Due(now)) { ManagedEvents().Complete(token_, now); return; }
        if (toggle_.Due(now)) {
            toggle_.Arm(now, 600);
            toggle_phase_ = !toggle_phase_;
            sc.avatar().mouth().setRotation(toggle_phase_ ? -25 : 25);
            sc.avatar().mouth().setWeight(65);
        }
        // A shake may show its expression without acquiring the neck.
        // Never replace an already owned tracking/gesture/manual command.
        auto& motion = sc.motion();
        if (!neck_owned_ && !neck_attempted_ && !motion.isModifyLocked() &&
            !motion.isMoving() && ManagedEvents().AcquireOptional(token_, GestureEvent::kNeck)) {
            neck_attempted_ = neck_owned_ = true;
            motion.setModifyLock(true);
            motion.moveWithSpeed(0, 0, 300, token_);
            neck_.Capture(motion, now);
        }
        if (neck_owned_ && !neck_.OwnsCurrent(motion)) {
            if (neck_.Poll(motion, now)) {
                motion.setModifyLock(false);
                ManagedEvents().ReleaseOptional(token_, GestureEvent::kNeck);
                neck_owned_ = false;
            }
        }
    }
    void Takeover(uint32_t now) {
        if (token_) ManagedEvents().Cancel(token_, now);
    }
private:
    bool Stop(const events::Context& context) {
        if (!owner_) return true;
        auto& sc = *owner_;
        if (face_owned_) {
            if (sc.hasAvatar()) {
                auto& av = sc.avatar();
                av.setModifyLock(false);
                av.leftEye().setVisible(left_visible_);
                av.rightEye().setVisible(right_visible_);
                av.mouth().setWeight(mouth_weight_);
                av.mouth().setRotation(mouth_rotation_);
                if (dizzy_ >= 0) av.removeDecorator(dizzy_);
                if (shy_ >= 0) av.removeDecorator(shy_);
            }
            dizzy_ = shy_ = -1;
            face_owned_ = false;
            restore_.Clear();
            toggle_.Clear();
            if (neck_owned_) sc.motion().setModifyLock(false);
            ManagedEvents().ReleaseStoppedResources(context.token, SceneEvent::kFace);
        }
        // Keep only the exact outstanding neck lease. A newer command
        // supersedes its revision; no stale restoration or stop is issued.
        if (neck_owned_ && !neck_.Poll(sc.motion(), context.now)) return false;
        neck_owned_ = neck_attempted_ = false;
        neck_.Reset();
        owner_ = nullptr;
        token_ = {};
        return true;
    }
    Modifiable* owner_ = nullptr;
    events::Token token_{};
    events::EventScheduler::Deadline restore_, toggle_;
    MotionCompletion neck_;
    bool face_owned_ = false, neck_owned_ = false, neck_attempted_ = false;
    bool left_visible_ = true, right_visible_ = true, toggle_phase_ = false;
    int mouth_weight_ = 0, mouth_rotation_ = 0, dizzy_ = -1, shy_ = -1;
};
inline ImuReactionController& ImuReaction() {
    static ImuReactionController controller;
    return controller;
}
} // namespace stackchan::stage1

namespace stackchan {
class ImuEventModifier : public Modifier {
public:
    explicit ImuEventModifier(uint32_t reactionDurationMs = 4000) : duration_(reactionDurationMs) {
        connection_ = GetHAL().onImuMotionEvent.connect([this](ImuMotionEvent event) {
            if (event == ImuMotionEvent::Shake) pending_.store(true);
        });
    }
    ~ImuEventModifier() { GetHAL().onImuMotionEvent.disconnect(connection_); }
    void onFaceTakeover(Modifiable&) override {
        pending_.store(false);
        stage1::ImuReaction().Takeover(GetHAL().millis());
    }
    void _update(Modifiable& sc) override {
        const uint32_t now = GetHAL().millis();
        if (!sc.hasAvatar() || stage1::IsAutonomousSceneActive() || stage1::IsConversationFaceActive()) {
            onFaceTakeover(sc);
            return;
        }
        if (pending_.exchange(false)) stage1::ImuReaction().Shake(sc, now, duration_);
        stage1::ImuReaction().Tick(sc, now);
    }
private:
    int connection_;
    std::atomic_bool pending_{false};
    uint32_t duration_;
};
} // namespace stackchan
