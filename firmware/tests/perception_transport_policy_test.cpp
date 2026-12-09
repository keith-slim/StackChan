#include <hal/board/perception_transport_policy.h>
#include <cassert>
using namespace stackchan::perception_transport;
int main() {
    assert(CaptureAllowed(false,false,false));
    assert(!CaptureAllowed(true,false,true));
    assert(CaptureAllowed(true,true,true));
    assert(!CaptureAllowed(true,true,false));
    assert(Next(Stage::Empty,true,true,true)==Action::Capture);
    for (auto stage : {Stage::Captured,Stage::Encoded}) {
        assert(Next(stage,false,true,true)==Action::Discard);
        assert(Next(stage,true,false,true)==Action::Discard);
        assert(Next(stage,true,true,true)==Action::Wait);
    }
    assert(Next(Stage::Captured,true,true,false)==Action::Encode);
    assert(Next(Stage::Encoded,true,true,false)==Action::Send);
    ReplyGate gate;
    gate.Sent(10,4,1000);
    assert(gate.Blocks(999,4) && !gate.Blocks(1000,4));
    assert(!gate.Blocks(999,5));
    gate.Received(9); assert(gate.Blocks(999,4));
    gate.Received(10); assert(!gate.Blocks(999,4));
    gate.Dropped(4,1500);
    assert(gate.Blocks(1000,4) && !CaptureAllowed(true,true,gate.frame!=0));
    assert(SendDeadline(0,1200000,640,480)==600000);
    assert(SendDeadline(900000,1200000,640,480)==1120000);
    assert(SendDeadline(0,750000,320,240)==150000);
}
