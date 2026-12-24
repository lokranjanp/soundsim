#pragma once
#include <string>
#include <vector>
#include "analysis/analysis.hpp"

namespace ss {

// Model-free acoustic breakdown & detected physical signatures extracted from an audio clip.
struct AudioSignatureProfile {
    int sampleRate = 0;
    int channels = 0;
    double durationSec = 0;
    double activeSec = 0;
    double rmsDbfs = -120;
    double peakDbfs = -120;
    double crestDb = 0;
    double frameCrestDb = 0;         // median short-window crest factor (pulse impulsiveness)

    // Global FFT / Welch spectral profile
    double dominantHz = 0;
    double spectralCentroidHz = 0;
    double rolloff85Hz = 0;
    double spectralFlatness = 0;     // 0 = pure tonal harmonics .. 1 = broadband noise
    double harmonicity = 0;          // 0..1 average harmonic prominence quality
    std::vector<BandEnergy> bands;
    std::vector<std::pair<double, double>> topPeaks;

    // Temporal / pitch contour profile
    double pitchLoHz = 0;            // 10th-percentile firing/fundamental frequency
    double pitchHiHz = 0;            // 95th-percentile firing/fundamental frequency
    double dynamicRatio = 1.0;       // pitchHiHz / pitchLoHz
    double maxOctavesPerSec = 0;     // fastest pitch rise rate (flywheel agility cue)
    bool hasRevOrSweep = false;
    bool hasThrottleLift = false;
    std::string activityProfile;     // "steady idle/cruise", "rev blips", "pull / acceleration"

    // Detected physical acoustic signatures (0..1 scores)
    double turboWhistleScore = 0;    // rising HF narrowband whistle (1.8-9.0 kHz)
    double bovFlutterScore = 0;      // post-lift 1.2-3.2 kHz hiss / 9-28 Hz compressor-surge chop
    double scWhineScore = 0;         // crank-locked ~12.2x Roots/TVS blower harmonic ladder
    double airCooledScore = 0;       // RPM-stationary high-Q structural/cooling-fin resonances
    double primaryWhineScore = 0;    // high-order straight-cut primary gear whine
    double crackleScore = 0;         // overrun/decel transient impulse bursts
    int detectedPops = 0;
    double unevennessScore = 0;      // uneven firing / half-order modulation strength
};

// Probabilistic match hypothesis for one engine preset.
struct CandidateMatch {
    std::string presetName;
    std::string layoutName;
    std::string description;
    double probability = 0;          // calibrated posterior probability in [0, 1]
    double rawScore = 0;
    double firingOrder = 0;
    double impliedMinRpm = 0;
    double impliedAvgRpm = 0;
    double impliedMaxRpm = 0;

    // Component sub-scores (each in [0, 1])
    double orderScore = 0;           // harmonic comb + cepstrum + envelope order alignment
    double subOrderScore = 0;        // firing-symmetry / uneven-order / bank-order match
    double rpmFitScore = 0;          // implied RPM trajectory fit to [idle, redline/limiter]
    double signatureScore = 0;       // forced-induction, air-cooled, primary whine, crackle match
    double timbreScore = 0;          // pulse crest, normalized spectral tilt & rev agility
    std::vector<std::string> reasons;
};

struct IdentifyOptions {
    std::string category = "car";    // required: "car" or "bike"
    double sliceStartSec = 0.0;
    double sliceDurSec = 0.0;        // 0 = full file
    int topN = 5;
};

struct IdentifyResult {
    std::string category;
    AudioSignatureProfile profile;
    std::vector<CandidateMatch> candidates; // sorted descending by probability
    double confidence = 0;                  // calibrated overall confidence [0, 1]
    std::string confidenceTier;             // "HIGH", "MEDIUM", "LOW"
    std::string summary;
    std::string error;
};

// Analyze an audio recording and probabilistically identify the matching engine within `opt.category`.
IdentifyResult identifyEngine(const std::vector<float>& interleaved, int sampleRate, int channels,
                              const IdentifyOptions& opt);

// Format a rich ANSI-themed breakdown & probabilistic identification report.
std::string formatIdentifyReport(const IdentifyResult& res, int topN = 5);

// Format compact JSON output for scripting/automation.
std::string formatIdentifyJson(const IdentifyResult& res, int topN = 5);

} // namespace ss
