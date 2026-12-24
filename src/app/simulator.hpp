#pragma once
#include <string>
#include <vector>
#include "core/config.hpp"
#include "sim/engine.hpp"
#include "sim/mixer.hpp"
#include "app/scenario.hpp"

namespace ss {

struct RenderOptions {
    int outSampleRate = 48000;
    int oversample = 2;              // sim rate = outSampleRate * oversample
    uint64_t seed = 1;
    std::string micName = "exhaust";
    std::string envName = "open";    // open, garage, tunnel
    double exhaustGain = 1.0, intakeGain = 1.0, bodyGain = 1.0, mechGain = 1.0;
    bool normalize = true;
    double targetPeakDbfs = -1.0;
    double gainDb = 0.0;             // used when normalize == false
    double maxRmsPaForFixedGain = 0; // optional reference
    std::string telemetryCsv;
    bool progress = true;
};

struct RenderResult {
    std::vector<float> audio;        // interleaved stereo (normalized or gain-scaled)
    double paToNormalized = 1.0;     // multiply normalized sample by 1/paToNormalized to get Pa
    int sampleRate = 48000;
    double peakPa = 0, rmsPa = 0;
    double exhaustShareDb = 0, intakeShareDb = 0, bodyShareDb = 0;
    double avgRpm = 0, minRpm = 0, maxRpm = 0;
    int afterfires = 0, misfires = 0;
    double wallSec = 0;
    std::string error;
    Telemetry finalTelemetry;
};

RenderResult renderScenario(const EngineConfig& cfg, const Scenario& sc, const RenderOptions& opt);

struct DynoPoint {
    double rpm = 0;
    double torqueNm = 0;
    double powerKw = 0;
    double bmepBar = 0;
    double imepBar = 0;
    double peakPBar = 0;
    double vePct = 0;
    double sparkDeg = 0;
    double lambda = 1;
    double boostBar = 0;
};

std::vector<DynoPoint> runDynoSweep(const EngineConfig& cfg, double fromRpm = 0, double toRpm = 0,
                                    double stepRpm = 250, double throttle = 1.0, uint64_t seed = 1);

} // namespace ss
