#include "person_search_policy.h"
#include <cstdlib>
using namespace stackchan::stage1;
static void check(bool ok) { if (!ok) std::abort(); }
int main() {
    static_assert(ObservedPersonSide(0.9f, true) == SearchSide::Right);
    static_assert(ObservedPersonSide(0.1f, false) == SearchSide::Left);
    static_assert(ObservedPersonSide(0.5f, true) == SearchSide::Unknown);
    static_assert(ObservedPersonSide(0.53f, true) == SearchSide::Right);
    static_assert(ObservedPersonSide(0.53f, false) == SearchSide::Unknown);
    static_assert(ObservedPersonSide(0.47f, true) == SearchSide::Left);
    for (int previous : {-1, 0, 1}) {
        auto right = DecodePersonSearch(EncodeResumeSearch(SearchSide::Right));
        auto left = DecodePersonSearch(EncodeResumeSearch(SearchSide::Left));
        auto center = DecodePersonSearch(EncodeResumeSearch(SearchSide::Unknown));
        check(right.resume && right.delta == 0 && right.Direction(previous) == 1);
        check(left.resume && left.delta == 0 && left.Direction(previous) == -1);
        check(center.resume && center.delta == 0 && center.Direction(previous) == (previous < 0 ? -1 : 1));
        for (int doa : {-900, -100, 0, 100, 900}) {
            auto initial = DecodePersonSearch(EncodeInitialSearch(doa));
            check(!initial.resume && initial.delta == std::clamp(doa, -700, 700));
            check(initial.Direction(previous) == (doa < 0 ? -1 : 1));
        }
    }
}
