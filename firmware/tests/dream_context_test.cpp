#include "stackchan/port_stage1/dream_context.h"
#include <cassert>
#include <cstring>
using namespace avatar_dream;
int main() {
    static_assert(COUNT==11 && static_cast<unsigned>(Motif::Computer)==5);
    assert(std::strcmp(Name(Motif::Music),"音楽")==0);
    assert(std::strcmp(Name(Motif::Computer),"パソコン")==0);
    for(unsigned i=0;i<COUNT;++i) assert(Name(static_cast<Motif>(i)));
    Begin(); Observe(static_cast<unsigned>(Motif::Computer));
    assert(Visible()==Motif::Computer && BeginTalk()==Motif::Computer);
    Observe(static_cast<unsigned>(Motif::Dog));
    assert(TalkMotif()==Motif::Computer);
    EndTalk(); assert(Suppressed() && !TalkLocked() && Visible()==Motif::None);
    Observe(static_cast<unsigned>(Motif::Cat)); Hide();
    assert(Last()==Motif::Cat && BeginTalk()==Motif::None);
    Observe(static_cast<unsigned>(Motif::Dog)); assert(TalkMotif()==Motif::None);
    EndTalk(); assert(End()==Motif::Cat);
    Begin(); Observe(static_cast<unsigned>(Motif::Coffee)); BeginTalk(); End(); EndTalk();
    assert(TalkMotif()==Motif::None && Visible()==Motif::None);
}
