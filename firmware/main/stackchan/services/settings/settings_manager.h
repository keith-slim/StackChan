#pragma once
#include "../../port_stage1/stage1_clock.h"
#include "../../port_stage1/perception_test.h"

namespace stackchan::stage1 {
class SettingsManager {
public:
    static Config Load();
    static bool Apply(Clock& clock, const Config& config);
    static DetectionTestConfig LoadDetectionTest();
    static bool SaveDetectionTest(const DetectionTestConfig& config);
    static int PerceptionFps();
    static bool SavePerceptionFps(int fps);
    static int PerceptionJpegQuality();
    static bool SavePerceptionJpegQuality(int quality);
private:
    static bool Save(const Config& config);
};
} // namespace stackchan::stage1
