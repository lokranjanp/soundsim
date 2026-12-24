#pragma once
#include <string>
#include <vector>
#include "core/config.hpp"

namespace ss {

struct CockpitOptions {
    EngineConfig initialConfig;
    bool hasCustomConfig = false;     // true when loaded from -c or --set overrides
    std::string initialTune = "stock";
    std::string initialMic = "exhaust";
    int outSampleRate = 48000;
    int oversample = 2;
    double gainDb = 0.0;
    std::vector<std::string> sets;    // optional --set overrides kept on custom config
};

// Launch the real-time interactive engine cockpit (macOS AudioToolbox).
int runLiveCockpit(const CockpitOptions& opt);

} // namespace ss
