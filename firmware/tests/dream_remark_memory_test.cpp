#include "stackchan/port_stage1/dream_remark_memory.h"
#include <cassert>
#include <cstring>
#include <string>

using avatar_dream::Motif;
using avatar_dream::RemarkMemory;
int main() {
    enum class Kind { None, SleepTalk };
    SpeechEventSlot<Kind> slot;
    sleep_transcript::Capture capture;
    RemarkMemory memory;
    SpeechEventReceipt receipt;
    auto begin = [&] {
        auto id = slot.Begin(Kind::SleepTalk, 0, &receipt);
        assert(id && slot.Advance(id, SpeechEventPhase::Playing));
        capture.Begin(id, receipt);
        capture.Start(id);
        return id;
    };
    auto finish = [&](uint32_t id, SpeechEventResult result) {
        capture.Finish(id, result);
        assert(!capture.Take(receipt)); // pending receipt cannot be consumed
        assert(slot.End(id, result));
        return capture.Take(receipt);
    };
    auto id = begin();
    capture.Append(id, "もうひとくち。");
    capture.Append(id, "おいしいね。");
    auto text = finish(id, SpeechEventResult::Completed);
    assert(text && psram_allocations == 1);
    auto* original = text.get();
    memory.Remember(Motif::Pudding, std::move(text));
    assert(memory.Dream() == Motif::Pudding);
    assert(memory.Payload() == original);
    assert(std::strcmp(memory.Payload(), "夢：プリン\n寝言：もうひとくち。おいしいね。") == 0);
    assert(!capture.Take(receipt));
    const auto old = receipt;

    id = begin();
    capture.Append(id - 1, "古い発話");
    capture.Append(id, "別の寝言");
    assert(!capture.Take(old));
    memory.Remember(Motif::None, finish(id, SpeechEventResult::Completed));
    assert(memory.Dream() == Motif::Pudding && psram_allocations == 1);

    id = begin();
    capture.Append(id, "失敗する寝言");
    assert(!finish(id, SpeechEventResult::Failed));
    assert(memory.Dream() == Motif::Pudding && psram_allocations == 1);

    id = begin();
    capture.Append(id, "一度目");
    capture.Start(id); // replaced TTS start: discard previous incomplete text
    capture.Append(id, "二度目");
    memory.Remember(Motif::Cat, finish(id, SpeechEventResult::Completed));
    assert(memory.Dream() == Motif::Cat);
    assert(std::strcmp(memory.Payload(), "夢：猫\n寝言：二度目") == 0);

    id = begin();
    memory.Remember(Motif::Dog, finish(id, SpeechEventResult::Completed));
    assert(memory.Dream() == Motif::None && !memory.Payload() && psram_allocations == 0);

    id = begin();
    capture.Append(id, std::string(sleep_transcript::Capacity - 1, 'a').c_str());
    memory.Remember(Motif::Dog, finish(id, SpeechEventResult::Completed));
    assert(memory.Dream() == Motif::None && psram_allocations == 0); // prefix exceeds wire limit

    id = begin();
    capture.Append(id, std::string(sleep_transcript::Capacity, 'x').c_str());
    capture.Append(id, "not a partial transcript");
    assert(!finish(id, SpeechEventResult::Completed) && psram_allocations == 0);

    id = begin();
    fail_psram_allocation = true;
    capture.Append(id, "RAM不足");
    fail_psram_allocation = false;
    capture.Append(id, "do not save partial text");
    assert(!finish(id, SpeechEventResult::Completed) && psram_allocations == 0);

    id = begin();
    capture.Append(id, "キャンセル");
    capture.Discard(receipt);
    capture.Append(id, "遅延コールバック");
    assert(!finish(id, SpeechEventResult::Canceled));
    assert(psram_allocations == 0);

    id = begin();
    capture.Append(id, "新しい昼寝");
    memory.Remember(Motif::Star, finish(id, SpeechEventResult::Completed));
    memory.Clear();
    assert(memory.Dream() == Motif::None && psram_allocations == 0);
}
