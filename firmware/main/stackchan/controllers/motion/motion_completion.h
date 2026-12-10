#pragma once
#include <cstdint>

namespace stackchan::stage1 {
// Read-only receipt for an exact existing Servo command. A new revision
// retires the old owner's receipt; it never stops the replacement.
class ServoCompletion {
public:
    template<class Servo>
    void Capture(Servo& servo, uint32_t now) {
        revision_ = servo.getCommandRevision();
        next_poll_ = now;
        captured_ = active_ = servo.isMotionAvailable();
        failed_ = !active_;
    }
    template<class Servo>
    bool OwnsCurrent(Servo& servo) const {
        return captured_ && servo.isMotionAvailable() && servo.getCommandRevision() == revision_;
    }
    template<class Servo>
    bool Poll(Servo& servo, uint32_t now) {
        if (active_ && !servo.isMotionAvailable()) { active_ = false; failed_ = true; }
        if (active_ && !OwnsCurrent(servo)) active_ = false;
        if (!active_) return true;
        if (static_cast<int32_t>(now - next_poll_) < 0) return false;
        next_poll_ = now + 200; // existing tracking feedback cadence
        if (!servo.isMoving()) active_ = false;
        if (!servo.isMotionAvailable()) { active_ = false; failed_ = true; }
        return !active_;
    }
    bool Active() const { return active_; }
    bool Failed() const { return failed_; }
    void Reset() { captured_ = active_ = failed_ = false; }
private:
    uint32_t revision_ = 0, next_poll_ = 0;
    bool captured_ = false, active_ = false, failed_ = false;
};

class MotionCompletion {
public:
    template<class Motion>
    void Capture(Motion& motion, uint32_t now) {
        yaw_.Capture(motion.yawServo(), now);
        pitch_.Capture(motion.pitchServo(), now);
    }
    template<class Motion>
    void CaptureChanged(Motion& motion, uint32_t now, uint32_t before_yaw, uint32_t before_pitch) {
        if (motion.yawServo().getCommandRevision() != before_yaw) yaw_.Capture(motion.yawServo(), now);
        if (motion.pitchServo().getCommandRevision() != before_pitch) pitch_.Capture(motion.pitchServo(), now);
    }
    template<class Motion>
    bool Poll(Motion& motion, uint32_t now) {
        const bool yaw = yaw_.Poll(motion.yawServo(), now);
        const bool pitch = pitch_.Poll(motion.pitchServo(), now);
        return yaw && pitch;
    }
    template<class Motion>
    bool OwnsCurrent(Motion& motion) const {
        return yaw_.OwnsCurrent(motion.yawServo()) && pitch_.OwnsCurrent(motion.pitchServo());
    }
    bool Active() const { return yaw_.Active() || pitch_.Active(); }
    bool Failed() const { return yaw_.Failed() || pitch_.Failed(); }
    void Reset() { yaw_.Reset(); pitch_.Reset(); }
private:
    ServoCompletion yaw_, pitch_;
};
} // namespace stackchan::stage1
