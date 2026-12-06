#include <network_manager.h>
#include <cassert>
int main() {
    NetworkManager n;
    assert(!n.Connected() && !n.ActivationRetryPending() && !n.ReconnectPending());
    n.SetConnected(true); n.SetActivationRetryPending(true);
    assert(n.Connected() && n.ActivationRetryPending());
    n.ScheduleReconnect(10);
    assert(n.ReconnectPending() && !n.ReconnectDue(2000009) && n.ReconnectDue(2000010));
    for (unsigned i=1;i<=6;++i) {
        assert(n.BeginAttempt()==i);
        auto delay=n.RetryAfterFailure(100);
        assert(delay==(i==1?4:i==2?8:i==3?16:30));
        assert(!n.ReconnectDue(99+delay*1000000LL));
        assert(n.ReconnectDue(100+delay*1000000LL));
    }
    n.Reconnected(); assert(!n.ReconnectPending());
    n.ScheduleReconnect(0); assert(n.BeginAttempt()==1);
    n.CancelReconnect(); assert(!n.ReconnectDue(99999999));
}
