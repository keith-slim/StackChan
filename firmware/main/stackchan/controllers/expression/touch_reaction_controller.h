#pragma once
#include "../../modifiable.h"
#include "../../events/core/controller_events.h"
#include "../../avatar/decorators/decorators.h"
#include "../../utils/random.h"
#include <hal/hal.h>
#include <memory>

namespace stackchan::stage1 {
// Stable controller owns the reaction and its restoration, independently of
// the Modifier instance that receives the head-pad signals. All methods
// execute under the existing LVGL serialization lock.
class TouchReactionController {
public:
    void Swipe(Modifiable& sc, uint32_t now) {
        if (!token_) {
            const bool accepted = ManagedControllers().touch_reaction.Offer(ManagedEvents(), now,
                [&](const events::Context&) {
                    owner_ = &sc;
                    previous_emotion_ = sc.avatar().getEmotion();
                    const auto angles = sc.motion().getCurrentAngles();
                    _prev_yaw = angles.x;
                    _prev_pitch = angles.y;
                    fallback_.Arm(now, 12000);
                    release_.Clear();
                    neck_owned_ = neck_superseded_ = false;
                    neck_completion_.Reset();
                    restore_emotion_ = true;
                    restore_neck_ = false;
                    visual_active_ = true;
                    return events::Result::Running;
                }, &token_, this,
                [](void* owner, const events::Context& context, events::Result) {
                    return static_cast<TouchReactionController*>(owner)->Stop(context);
                });
            if (!accepted) return;
        }
        if (!visual_active_) return;
        release_.Clear();
        auto& face = sc.avatar();
        // 视觉反馈
        face.setEmotion(avatar::Emotion::Happy);

        // 添加爱心装饰
        int duration = Random::getInstance().getInt(1500, 2500);
        face.removeDecorator(_heart_decorator_id);
        face.removeDecorator(_shy_decorator_id);
        _heart_decorator_id =
            face.addDecorator(std::make_unique<avatar::HeartDecorator>(lv_screen_active(), duration, 500));
        _shy_decorator_id = face.addDecorator(std::make_unique<avatar::ShyDecorator>(lv_screen_active(), duration));

        PerformMotion(sc, now);
    }
    void Release(uint32_t now, uint32_t delay) {
        if (token_) release_.Arm(now, delay);
    }
    void Tick(uint32_t now) {
        if (token_ && neck_owned_ && !neck_completion_.OwnsCurrent(owner_->motion())) {
            neck_superseded_ = true;
            // A replacement on one axis does not prove that the other axis
            // stopped. Retire both leases only after the old pair settles.
            if (neck_completion_.Poll(owner_->motion(), now)) {
                ManagedEvents().ReleaseOptional(token_, kNeck);
                neck_owned_ = false;
            }
        }
        if (token_ && (release_.Due(now) || fallback_.Due(now)))
            Finish(now, true, true, events::Result::Completed);
    }
    void Takeover(uint32_t now, bool restore_emotion) {
        Finish(now, restore_emotion, false, events::Result::Canceled);
    }
private:
    static constexpr auto kNeck = GestureEvent::kNeck;
    void Finish(uint32_t now, bool restore_emotion, bool restore_neck, events::Result result) {
        if (!token_) return;
        restore_emotion_ = restore_emotion;
        restore_neck_ = restore_neck;
        ManagedEvents().Complete(token_, now, result);
    }
    bool Stop(const events::Context& context) {
        const auto now = context.now;
        if (!owner_) return true;
        auto& sc = *owner_;
        if (visual_active_) {
            if (sc.hasAvatar()) {
                if (restore_emotion_ && sc.avatar().getEmotion() == avatar::Emotion::Happy)
                    sc.avatar().setEmotion(previous_emotion_);
                if (_heart_decorator_id >= 0) sc.avatar().removeDecorator(_heart_decorator_id);
                if (_shy_decorator_id >= 0) sc.avatar().removeDecorator(_shy_decorator_id);
            }
            _heart_decorator_id = _shy_decorator_id = -1;
            // Never restore a neck position that has been replaced by a
            // newer explicit command. An event without a neck lease cannot
            // issue a restoration command in the first place.
            if (restore_neck_ && neck_owned_ && neck_completion_.OwnsCurrent(sc.motion()) &&
                !sc.motion().isModifyLocked()) {
                sc.motion().moveWithSpeed(_prev_yaw, _prev_pitch, 200, context.token);
                neck_completion_.Capture(sc.motion(), now);
            }
            visual_active_ = false;
            release_.Clear();
            fallback_.Clear();
            token_ = {};
        }
        ManagedEvents().ReleaseStoppedResources(context.token, SceneEvent::kFace);
        if (neck_owned_ && !neck_completion_.Poll(sc.motion(), now)) return false;
        neck_owned_ = false;
        owner_ = nullptr;
        return true;
    }
    void PerformMotion(Modifiable& sc, uint32_t now) {
        auto& motion = sc.motion();
        if (neck_owned_ && !neck_completion_.OwnsCurrent(motion)) {
            // A legacy/manual owner has already replaced our physical target.
            // Retire only our lease and never issue another old-origin move.
            neck_superseded_ = true;
        }
        if (neck_superseded_ || motion.isModifyLocked() || motion.isMoving()) return;
        if (!ManagedEvents().AcquireOptional(token_, kNeck)) return;
        int action = Random::getInstance().getInt(0, 2);
        int speed  = Random::getInstance().getInt(300, 500);

        int32_t target_yaw   = _prev_yaw;
        int32_t target_pitch = _prev_pitch;

        switch (action) {
            case 0:  // 抬头
                target_pitch += Random::getInstance().getInt(150, 250);
                target_yaw += Random::getInstance().getInt(-50, 50);
                break;
            case 1:  // 歪头
                target_pitch -= Random::getInstance().getInt(0, 50);
                target_yaw += (Random::getInstance().getInt(0, 1) == 0 ? 150 : -150);
                break;
            case 2:  // 大幅度开心
                target_pitch += Random::getInstance().getInt(250, 400);
                break;
        }

        // 自然范围限制
        target_pitch = uitk::clamp(target_pitch, 0, 540);
        target_yaw   = uitk::clamp(target_yaw, -512, 512);

        motion.moveWithSpeed(target_yaw, target_pitch, speed, token_);
        neck_completion_.Capture(motion, now);
        neck_owned_ = true;
    }
    Modifiable* owner_ = nullptr;
    events::Token token_;
    events::EventScheduler::Deadline release_, fallback_;
    MotionCompletion neck_completion_;
    bool visual_active_ = false, neck_owned_ = false, neck_superseded_ = false;
    bool restore_emotion_ = true, restore_neck_ = false;
    int _heart_decorator_id = -1, _shy_decorator_id = -1;
    avatar::Emotion previous_emotion_ = avatar::Emotion::Neutral;
    int32_t _prev_yaw = 0, _prev_pitch = 0;
};
inline TouchReactionController& TouchReaction() {
    static TouchReactionController controller;
    return controller;
}
} // namespace stackchan::stage1
