#include "stackchan/port_stage1/dream_context.h"
#include <cassert>
using namespace avatar_dream;
int main() {
    Begin();
    Observe(static_cast<unsigned>(Motif::Cat));
    assert(CompletedTalkMotif()==Motif::None); // dream alone
    Hide();
    assert(Last()==Motif::Cat && BeginTalk()==Motif::None);
    Observe(static_cast<unsigned>(Motif::Dog)); // locked, no new association
    EndTalk(true);
    assert(CompletedTalkMotif()==Motif::None); // sleep talk alone
    Observe(static_cast<unsigned>(Motif::Dog));
    assert(BeginTalk()==Motif::Dog);
    EndTalk(); // canceled / rejected / failed
    assert(CompletedTalkMotif()==Motif::None);
    Observe(static_cast<unsigned>(Motif::Heart));
    assert(BeginTalk()==Motif::Heart);
    EndTalk(true);
    assert(CompletedTalkMotif()==Motif::Heart);
    Observe(static_cast<unsigned>(Motif::Car));
    assert(Last()==Motif::Car && CompletedTalkMotif()==Motif::Heart);
    assert(BeginTalk()==Motif::Car);
    EndTalk(false);
    assert(CompletedTalkMotif()==Motif::Heart); // later failed talk does not overwrite
    Observe(static_cast<unsigned>(Motif::Star));
    assert(BeginTalk()==Motif::Star);
    EndTalk(true);
    assert(CompletedTalkMotif()==Motif::Star); // latest successful overlap
    Hide();
    assert(BeginTalk()==Motif::None);
    EndTalk(true);
    assert(CompletedTalkMotif()==Motif::Star);
    End();
    assert(CompletedTalkMotif()==Motif::None);
    Begin();
    assert(CompletedTalkMotif()==Motif::None);
    Observe(static_cast<unsigned>(Motif::Coffee));
    BeginTalk();
    End(); // wake interrupted pending sleep talk
    EndTalk(true);
    assert(CompletedTalkMotif()==Motif::None);
}
