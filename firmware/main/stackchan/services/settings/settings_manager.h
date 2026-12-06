#pragma once
#include "../../port_stage1/stage1_clock.h"

namespace stackchan::stage1 {
class SettingsManager {
public:
    static Config Load();
    static bool Apply(Clock& clock, const Config& config);
private:
    static bool Save(const Config& config);
};
} // namespace stackchan::stage1
