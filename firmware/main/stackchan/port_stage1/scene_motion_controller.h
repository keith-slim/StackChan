#pragma once
#include <stackchan/motion/motion.h>

namespace stackchan::stage1 {
class SceneMotionController {
public:
    bool Held() const { return held_; }
    bool Owned() const { return owned_; }
    const uitk::Vector2i& Saved() const { return saved_; }
    void Hold() { held_ = true; }
    void SetRestore(bool restore) { restore_ = restore; }
    void Acquire(motion::Motion& motion) {
        if (!owned_) AcquireAt(motion.getCurrentAngles());
    }
    void AcquireAt(uitk::Vector2i origin) {
        if (!owned_) Capture(origin);
    }
    void Capture(uitk::Vector2i origin) {
        saved_ = origin;
        owned_ = true;
    }
    void Release(motion::Motion& motion, bool restore, events::Token event = {}) {
        if (owned_ && restore && restore_ && !held_)
            motion.moveWithSpeed(saved_.x, saved_.y, 120, event);
        owned_ = false;
        restore_ = false;
        held_ = false;
    }
private:
    bool held_ = false;
    bool owned_ = false;
    bool restore_ = false;
    uitk::Vector2i saved_{0, 0};
};
} // namespace stackchan::stage1
