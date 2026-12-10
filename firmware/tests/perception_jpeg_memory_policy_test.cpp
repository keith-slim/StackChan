#include "hal/board/perception_jpeg_memory_policy.h"
#include <cassert>
using namespace stackchan::perception::jpeg_memory;
int main() {
    static_assert(BlockBytes(320,240,153600)==10240);
    static_assert(BlockBytes(320,240,230400)==15360);
    static_assert(BlockBytes(640,480,614400)==0);
    static_assert(BlockBytes(320,240,153599)==0);
    assert(!CanStage({21763,7936,16000,7936},10240));
    assert(CanStage({32768,16384,20000,16384},10240));
    assert(!CanStage({32768,10240,20000,10240},10240));
    assert(!CanStage({32768,16384,10240,8192},10240));
    assert(!CanStage({16383,16384,20000,8192},10240));
    assert(!CanStage({32768,16384,20000,8192},0));
    assert(HasReserve({16384,4096,3072,768}));
    assert(!HasReserve({16384,4096,3072,767}));
}
