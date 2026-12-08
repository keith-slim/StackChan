#include <stackchan/controllers/subtitle/subtitle_timing.h>
#include <cassert>

using namespace stackchan::stage1::subtitle_timing;
int main() {
    assert(GeneratedPageDurationMs("猫。") == 333);
    assert(GeneratedPageDurationMs("こんにちは。") == 600);
    assert(GeneratedPageDurationMs("hello") == 500);
    assert(GeneratedPageDurationMs("😺猫") == 333);
    assert(Due(0, 0));
    assert(!Due(332, 333));
    assert(Due(333, 333));
    // A first page delivered at 2000 ms still has its original deadline.
    auto deadline = NextGeneratedDeadline(0, "最初の文。");
    assert(deadline == 500 && Due(2000, deadline));
    deadline = NextGeneratedDeadline(deadline, "次の文。");
    assert(deadline == 900 && Due(2000, deadline));
    assert(!Due(0, 900));
}
