#pragma once
#include <string>
#include <vector>
#include "core/dsp.hpp"

namespace ss {

// Lightweight stereo acoustic environment processor (at output sample rate) for
// open air (dry), enclosed concrete garage, or concrete highway tunnel acoustics.
class Environment {
public:
    static std::vector<std::string> names();
    bool configure(const std::string& envName, double sampleRate);
    void process(double inL, double inR, double& outL, double& outR);
    void reset();
    const std::string& name() const { return name_; }
    bool active() const { return active_; }

private:
    struct Comb {
        DelayLine dl;
        OnePoleLP lp;
        double delaySamples = 100;
        double fb = 0.5;
        double process(double x) {
            double y = dl.read(delaySamples);
            double f = lp.process(y);
            dl.push(x + fb * f);
            return y;
        }
        void clear() { dl.clear(); lp.s = 0; }
    };
    struct Tap { double delaySamples; double gL, gR; };

    std::string name_ = "open";
    bool active_ = false;
    double wet_ = 0.0, erWet_ = 0.0;
    DelayLine erL_, erR_;
    std::vector<Tap> taps_;
    std::vector<Comb> combsL_, combsR_;
    OnePoleHP wetHP_;
};

} // namespace ss
