#pragma once
#include <string>
#include <vector>

namespace ss {

struct BandEnergy {
    std::string label;
    double lowHz = 0, highHz = 0;
    double relDb = -120;      // relative to total RMS
    double rmsPa = 0;
};

struct OrderPeak {
    double order = 0;         // cycles per crank revolution
    double freqHz = 0;
    double ampDb = -120;      // relative to strongest order/bin
};

struct AcousticReport {
    int sampleRate = 0;
    int channels = 0;
    double durationSec = 0;
    double peakPa = 0;
    double rmsPa = 0;
    double peakSplDb = 0;
    double rmsSplDb = 0;
    double crestDb = 0;
    double dcOffset = 0;
    double stereoCorr = 1.0;
    double spectralCentroidHz = 0;
    int nanCount = 0;
    int clipCount = 0;
    double dominantHz = 0;
    std::vector<BandEnergy> bands;
    std::vector<std::pair<double, double>> topPeaks;  // (freqHz, dB rel peak)
    std::vector<OrderPeak> orders;                    // populated when rpm > 0
};

// Analyze mono/stereo signal in Pascals (unnormalized) or normalized units.
// If analyzeRpm > 0, evaluates engine orders over the selected slice (or whole signal).
AcousticReport analyzeSignal(const std::vector<float>& interleaved, int sampleRate, int channels,
                             double paScale = 1.0, double analyzeRpm = 0.0,
                             double sliceStartSec = 0.0, double sliceDurSec = 0.0);

std::string formatReport(const AcousticReport& r, int numCylinders = 0, bool isPa = true);

} // namespace ss
