#include "stackchan/controllers/subtitle/caption_presentation.h"
#include <cassert>
using namespace stackchan::events;
using namespace stackchan::stage1;
int main() {
    EventManager<4> manager;
    constexpr auto caption = CaptionPresentation::kResource;
    CaptionPresentation display;
    assert(manager.ResourcesAvailable(caption));
    assert(display.Reserve(manager)); // unread pre-start text
    assert(!manager.ResourcesAvailable(caption) && !display.Visible());
    assert(display.Show(manager));
    const auto first = display.Revision();
    assert(display.Matches(first));
    display.ReleaseReservation(); // still visible after audio end
    assert(!manager.ResourcesAvailable(caption));
    CaptionPresentation other;
    assert(!other.Show(manager));
    assert(display.Show(manager)); // next live/review phrase
    const auto second = display.Revision();
    assert(second != first && !display.Matches(first));
    assert(display.Matches(second));
    display.Hide();
    assert(!display.Matches(second) && manager.ResourcesAvailable(caption));
    assert(other.Reserve(manager));
    other.ReleaseReservation(); // canceled before any visible text
    assert(manager.ResourcesAvailable(caption));
    assert(other.Show(manager));
    assert(other.Revision() != second);
    display.Hide(); // old owner cannot clear a different lease
    assert(!manager.ResourcesAvailable(caption));
    other.Hide();
    assert(manager.ResourcesAvailable(caption));
}
