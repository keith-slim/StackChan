#pragma once
// Test-only transport adapter. Uses the production receipt/token types;
// never included in the ESP-IDF component or used for a firmware build.
#include <device_state.h>
#include <speech_event_lifecycle.h>
#include <string>
#include <cassert>
class Application {
public:
    enum class Kind { None, Speech };
    static Application& GetInstance() { static Application app; return app; }
    bool IsAnnouncementActive() const { return slot.CurrentKind() != Kind::None; }
    uint8_t ActiveSleepAnnouncement() const { return 0; }
    DeviceState GetDeviceState() const { return IsAnnouncementActive() ? kDeviceStateSpeaking : kDeviceStateIdle; }
    bool RequestAnnouncement(const char* kind, const char*, bool, SpeechEventReceipt* receipt = nullptr, AudioActivityToken activity = {}) {
        if (receipt) receipt->reset();
        if (reject) return false;
        auto id = slot.Begin(Kind::Speech, 0, receipt, activity);
        if (!id) return false;
        assert(slot.Advance(id, SpeechEventPhase::Playing));
        last_kind = kind;
        ++requests;
        return true;
    }
    bool CancelAnnouncement(const SpeechEventReceipt& receipt) {
        if (slot.IdForReceipt(receipt)) { ++cancel_requests; return true; }
        return SpeechResult(receipt) != SpeechEventResult::Pending;
    }
    void DiscardSleepTranscript(const SpeechEventReceipt&) {}
    void CancelSleepAnnouncement() { if (last_kind == "sleep_talk" || last_kind == "snore") Finish(SpeechEventResult::Canceled); }
    void Finish(SpeechEventResult result) { auto event=slot.Current(); if (event.id) assert(slot.End(event.id,result)); }
    AudioActivityToken Activity() const { return slot.Current().activity; }
    bool reject=false;
    unsigned requests=0, cancel_requests=0;
    std::string last_kind;
private:
    SpeechEventSlot<Kind> slot;
};
