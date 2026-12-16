#include <cassert>
#include <cmath>
#include <cstring>

#include "stackchan/port_stage1/wake_model_settings.h"

using namespace stackchan::stage1::wake_model;

int main() {
    assert(IsSupportedModel(kHiStackChan));
    assert(IsSupportedModel(kHiEsp));
    assert(IsSupportedModel(kKonnichihaEsp));
    assert(IsSupportedModel(kMicro));
    assert(!IsSupportedModel("wn10_ja_airisu"));
    assert(!IsSupportedModel(""));
    assert(!IsSupportedModel(nullptr));
    assert(IsWakeNetModel(kHiEsp));
    assert(!IsWakeNetModel(kMicro));
    assert(IsMicro(kMicro));
    assert(!IsMicro(kHiStackChan));

    // Unknown/legacy stored values fall back to the shipped fixed model.
    assert(std::strcmp(Normalize(nullptr), kFallback) == 0);
    assert(std::strcmp(Normalize("wn10_ja_airisu"), kFallback) == 0);
    assert(std::strcmp(Normalize(kHiEsp), kHiEsp) == 0);
    assert(std::strcmp(Normalize(kMicro), kMicro) == 0);

    // Shared sensitivity: 0 = S3 default for micro, else percent.
    assert(std::fabs(MicroThreshold(0) - 0.60f) < 1e-6f);
    assert(std::fabs(MicroThreshold(40) - 0.40f) < 1e-6f);
    assert(std::fabs(MicroThreshold(90) - 0.90f) < 1e-6f);

    // WakeNet-to-WakeNet needs reboot; micro switches live.
    assert(NeedsReboot(kHiStackChan, kHiEsp));
    assert(!NeedsReboot(kHiStackChan, kHiStackChan));
    assert(!NeedsReboot(kHiStackChan, kMicro));
    assert(!NeedsReboot(kMicro, kHiEsp));
    return 0;
}
