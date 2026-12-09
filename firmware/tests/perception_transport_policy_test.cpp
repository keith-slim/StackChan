#include <hal/board/perception_transport_policy.h>
#include <cassert>
using namespace stackchan::perception_transport;
int main() {
    LocalBackoff pressure;
    assert(!pressure.Stalled(100000) && pressure.Deadline(150000)==150000);
    pressure.Pressure(100000);
    assert(pressure.DelayUs()==1000 && pressure.Deadline(150000)==124000);
    pressure.Pressure(101000);
    assert(pressure.DelayUs()==2000);
    pressure.Pressure(103000);
    assert(pressure.DelayUs()==4000);
    assert(!pressure.Stalled(123999) && pressure.Stalled(124000));
    assert(pressure.Deadline(120000)==120000);
    pressure.Sent();
    assert(!pressure.Stalled(200000) && pressure.Deadline(250000)==250000);
    pressure.Pressure(200000);
    assert(pressure.DelayUs()==1000 && pressure.Deadline(250000)==224000);
    assert(WaitUs(100000,100000,false,false,0)==0);
    assert(WaitUs(100000,105000,false,false,0)==5000);
    assert(WaitUs(100000,150000,false,false,0)==10000);
    assert(WaitUs(100000,150000,true,false,0)==0);
    assert(WaitUs(100000,100000,true,true,104000)==4000);
    assert(WaitUs(100000,100000,false,true,120000)==10000);
    assert(WaitUs(100000,100000,true,true,99999)==0);
    assert(CaptureAllowed(false,false));
    assert(CaptureAllowed(false,true));
    assert(CaptureAllowed(true,true));
    assert(!CaptureAllowed(true,false));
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
    assert(gate.Blocks(1000,4) && !CaptureAllowed(true,gate.frame!=0));
    assert(SendDeadline(0,1200000,640,480)==600000);
    assert(SendDeadline(900000,1200000,640,480)==1120000);
    assert(SendDeadline(0,750000,320,240)==150000);
}
