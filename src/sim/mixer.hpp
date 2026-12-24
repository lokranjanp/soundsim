#pragma once
#include <string>
#include <vector>
#include "core/dsp.hpp"
#include "sim/engine.hpp"

namespace ss {

struct MicSpec {
    std::string name;
    double x = 0, y = 0, z = 1.2;   // vehicle frame: x right, y forward, z up (m)
    double spacing = 0.30;          // A-B stereo pair spacing
    bool interior = false;          // cabin/helmet transmission filtering
    std::string description;
};

std::vector<std::string> micNames();
bool makeMic(const std::string& name, const EngineSim& eng, MicSpec& out);

// Free-field propagation from each point source to a spaced stereo pair: 1/r spreading,
// propagation delay, a ground reflection (image source) and optional interior filtering.
class Mixer {
public:
    void configure(const std::vector<SourceInfo>& sources, const MicSpec& mic, double fs);
    void process(const std::vector<double>& src, double& L, double& R);
    void setKindGain(SourceKind k, double g) { kindGain_[(int)k] = g; }
    // running mean-square of each source kind at the left capsule (Pa^2)
    double kindPower(SourceKind k) const { return n_ > 0 ? kindPow_[(int)k] / n_ : 0; }
    void resetStats() { for (auto& p : kindPow_) p = 0; n_ = 0; }
    const MicSpec& mic() const { return mic_; }
private:
    struct Tap { int src; double delay; double gain; int kind; OnePoleLP lp1, lp2; bool filt; };
    std::vector<DelayLine> lines_;
    std::vector<Tap> taps_[2];
    std::vector<int> kinds_;
    double kindGain_[kNumSourceKinds] = {1, 1, 1};
    double kindPow_[kNumSourceKinds] = {0, 0, 0};
    double n_ = 0;
    MicSpec mic_;
};

// Output-rate natural acoustic finishing stage: subtle 4-line Hadamard diffuse outdoor space,
// 95 Hz cabin body resonance (when interior), DC blocking, and optional live auto-leveler +
// smooth soft-knee limiter (clean up to 0.6, rounds off smoothly above).
class MasterStage {
public:
    void configure(const std::string& micName, double outSampleRate);
    void reset();
    // Apply natural space & cabin boom in Pascals (preserves true physical SPL calibration).
    void processSpace(double inL, double inR, double& outL, double& outR);
    // Live-playback recorder AGC + smooth soft limiter (input in Pa, output in [-1, 1]).
    void processLive(double inL, double inR, double vol, float& outL, float& outR);
    static double softLimit(double x);

private:
    DelayLine fdn_[4];
    double fdnLen_[4] = {1400, 1780, 1970, 2100};
    OnePoleLP fdnLp_[4];
    OnePoleHP dcL_, dcR_;
    Biquad boomL_, boomR_;
    double wet_ = 0.07;
    bool cabinBoom_ = false;
    double env_ = 0.0, agcGain_ = 0.04;
};

} // namespace ss
