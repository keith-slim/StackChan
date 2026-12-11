#include <stackchan/port_stage1/perception_test.h>
#include <cassert>
using namespace stackchan::stage1;
int main() {
    DetectionTestConfig c;
    assert(c.Valid() && c.Body() && c.Face() && c.Gaze());
    for (int m=1;m<=7;++m) {
        c.mask=m;
        assert(c.Valid());
        assert(c.Body()==bool(m&1));
        assert(c.Face()==bool(m&2));
        assert(c.Gaze()==bool(m&4));
    }
    c.mask=0; assert(!c.Valid());
    c.mask=8; assert(!c.Valid());
    c=DetectionTestConfig{}; c.contact=c.away; assert(!c.Valid());
    c=DetectionTestConfig{}; c.body_threshold=0; assert(!c.Valid());
    c=DetectionTestConfig{}; c.face_follow=101; assert(!c.Valid());
    c=DetectionTestConfig{}; c.min_face=15; assert(!c.Valid());
    c=DetectionTestConfig{}; c.nms=101; assert(!c.Valid());
    assert(!DetectionTestExpired(5999,0));
    assert(DetectionTestExpired(6000,0));
    assert(!DetectionTestExpired(4998,UINT32_MAX-1000));
    assert(DetectionTestExpired(4999,UINT32_MAX-1000));
    DetectionTestConfig custom;
    custom.body_threshold=27; custom.body_follow=44; custom.face_threshold=49;
    custom.face_follow=61; custom.nms=32; custom.min_face=39; custom.contact=18; custom.away=30;
    custom.mask=5; custom.revision=123;
    const auto restored=DetectionTestConfig::FromValues(custom.Values());
    assert(restored.Valid() && restored.Values()==custom.Values() && restored.revision==0);
}
