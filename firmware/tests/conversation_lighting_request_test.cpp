#include <stackchan/controllers/lighting/conversation_lighting_request.h>
#include <cassert>

using stackchan::stage1::ConversationLightingRequest;
using Result = ConversationLightingRequest::Result;

int main() {
    ConversationLightingRequest request;
    bool available = false;
    unsigned attempts = 0, applied = 0;
    ConversationLightingRequest::Color last{};
    auto apply = [&](auto color) {
        ++attempts;
        if (!available) return false;
        ++applied;
        last = color;
        return true;
    };
    assert(request.Try(0, apply) == Result::None && attempts == 0);
    request.Submit({0, 50, 0, false}, 1000);
    assert(request.Try(1000, apply) == Result::Deferred && attempts == 1);
    assert(request.Pending());
    assert(request.Try(1099, apply) == Result::None && attempts == 1);
    assert(request.Try(1100, apply) == Result::None && attempts == 2);
    available = true;
    assert(request.Try(1200, apply) == Result::Recovered && attempts == 3);
    assert(request.Age(1200) == 200 && !request.Pending());
    assert(last.green == 50 && !last.random && applied == 1);
    assert(request.Try(1300, apply) == Result::None && attempts == 3);

    // An intervening response supersedes the stale green request.
    available = false;
    request.Submit({0, 50, 0, false}, 2000);
    assert(request.Try(2000, apply) == Result::Deferred);
    request.Submit({0, 0, 50, false}, 2001);
    assert(request.Try(2001, apply) == Result::Deferred);
    request.Submit({0, 0, 0, true}, 2002);
    assert(request.Try(2002, apply) == Result::Deferred);
    available = true;
    assert(request.Try(2102, apply) == Result::Recovered && last.random && applied == 2);

    // Conversation end, explicit LED operation and shutdown all cancel the
    // pending request through the same Cancel path. No late restoration.
    available = false;
    request.Submit({0, 50, 0, false}, 3000);
    assert(request.Try(3000, apply) == Result::Deferred);
    assert(request.Cancel() && !request.Pending() && !request.Cancel());
    available = true;
    assert(request.Try(3100, apply) == Result::None && applied == 2);

    request.Submit({0, 50, 0, false}, 4000);
    assert(request.Try(4000, apply) == Result::Applied && last.green == 50);
    assert(!request.Pending());

    // millis() wrap-around is handled by unsigned elapsed time.
    constexpr uint32_t near_wrap = 0xfffffff0u;
    available = false;
    request.Submit({0, 0, 50, false}, near_wrap);
    assert(request.Try(near_wrap, apply) == Result::Deferred);
    available = true;
    assert(request.Try(near_wrap + 99u, apply) == Result::None);
    assert(request.Try(near_wrap + 100u, apply) == Result::Recovered && last.blue == 50);
}
